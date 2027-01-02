//! Solvent syntax tree and source spans. Parsing, printing, and highlighting share these types.
//!
//! Only values inside `hint(…)` clauses are seeds a solve may write back.

mod beam;
mod highlight;
mod ligatures;
mod lexer;
mod measured;
mod names;
mod notation;
mod object;
mod parser;
mod print;
mod scenario;
mod source;
mod symbols;
mod words;
mod written;

pub use beam::BeamDecl;
pub use highlight::{highlight, Tint};
pub use ligatures::{ligatures, Ligature};
pub use measured::{Integration, Measured, Measurement, Measuring};
pub(crate) use highlight::with_comments;
pub use names::{entity_name, hidden, name_uses, NameUse};
pub use crate::model::kind_initial;
pub use parser::{parse, parse_from, parse_with_limits, ParseLimits};
pub(crate) use parser::{reference_at, sweep_of, SweepParts, SWEPT_RETIRED};
pub use print::{bounded, operator_text, render_flat, write_stmt_to, PrintError};
pub(crate) use print::{sel_text, write_faces, written_parts};
pub use scenario::{Item, ItemKind, LoadText, RequirementText, Scenario};
pub use symbols::{symbols, Occurrence, Symbol, SymbolKind, Symbols};
pub use source::{line_col, Module, Name, Program, StmtId, SynErr, Use, MAX_STMTS, MAX_TEXT};
pub use words::{equal_kind, is_name, is_word, reserved_word};
pub use written::{Binds, Lowered, OpArg, RateOf, Written, ARG_RATES, WITHIN};
pub(crate) use written::{bind, bound_key, bound_name, unbound};
pub use crate::vocab::{camel, num, one_of, snake, BodyWord, Cmp, Span};

use crate::constraints::{CKind, Fixity};
use crate::model::EntKind;
use crate::style::Classes;
use crate::units::Quantity;
pub(crate) use names::{build_rank, names_bound, slots, decl_head, ref_text, under_root};
pub(crate) use print::{inst_val_text, instance_call_text};
pub(crate) use print::{negated, solid_word, turned};
pub(crate) use print::{decl_args, hint_clause, kid_seed_text, said, said_text, Said};

/// A component point traced over a numeric formal, with domain endpoints kept as expressions.
#[derive(Clone, Debug)]
pub struct CurveSpec {
    pub target: CurveTarget,
    /// The numeric formal that runs — `theta`.
    pub swept: Name,
    /// `in (a, b)`, as written.
    pub domain: (String, String),
    /// A second formal that runs, and its interval: `over (phi in (a, b), s in (c, d))` — a
    /// surface traced in space (#326 R5).  `None` for a curve.
    pub second: Option<(Name, (String, String))>,
    /// What the intervals' ends worked out to, the first formal's two and then the second's: held
    /// to what each formal is where that is known (`CurveSpec::runs`).  Empty as written.
    pub ends: Vec<crate::expr::Aff>,
    /// What the flattener resolved the target to — `None` until it has, or when it could not.
    pub of: Option<CurveOf>,
}

/// The instance a curve's point belongs to, resolved: the absolute prefix of the instance
/// (`leg.`, or a phantom `#c12.` for one written in place), and the point's name under it
/// (`toe`, `sub.pt`).  No instance (`""`) for a point of the drawing itself, followed along a
/// declared parameter (#391 S4), its name absolute.
#[derive(Clone, Debug)]
pub struct CurveOf {
    pub instance: String,
    pub point: String,
}

/// Where a curve's point comes from — see `CurveSpec`.
#[derive(Clone, Debug)]
pub enum CurveTarget {
    /// `leg.toe`: a point of an instance the drawing holds.
    Drawn(Ref),
    /// `Leg(axle, pivot).toe`: an instance written in place, never drawn, and the point's path
    /// inside it.  The instance's name is a key the source cannot write.
    Anon(Instance, Ref),
}

#[derive(Clone, Debug, Default)]
pub struct Component {
    pub name: Option<Name>,
    pub formals: Vec<Formal>,
    pub body: Vec<Stmt>,
    pub span: Span,
    /// Which of the program's `modules` it was read from; `None` for one the document wrote.
    pub module: Option<usize>,
    /// `component Sphere(center: point, r: Length) := { p | p distance(r) center }` — a family
    /// of sets (§6.21): an instance *is* the set, its formals its named parts.  The body is
    /// empty; what being on the set means is the literal's.
    pub set: Option<SetLit>,
    /// `component Run(a: face, b: face, r: Length) symmetric(a, b) := { p | … }` (#415): a set
    /// family that is **the same set whichever order its listed formals are given in** — each
    /// item a formal, or a tuple of formals that change places together
    /// (`symmetric((a, la), (b, lb))`).  Empty for a family that says no such thing, and for every
    /// other component.  What the elaborator does with it is `flatten::same`.
    pub symmetric: Vec<Vec<Name>>,
    /// `component inv(a: Angle) := tan(a) * 1rad - a` — **a function of numbers** (#825): its
    /// expression, and where it stands.  No instance of it is made: a call is a number, and means
    /// what writing the expression out where it stands would mean (`crate::numbers`).
    pub number: Option<(String, Span)>,
    /// `component Shaft(…) gives (nose: face, seat: Seat) { … }` (#2015): **what it gives**, each
    /// a name of its body or a formal and the type it is given as, written as an interface's
    /// members are.  From outside, an instance has these names and its own frame, and nothing
    /// else (`flatten::gives`).  `None` where the definition has no such clause.
    pub gives: Option<Vec<Formal>>,
}

impl Component {
    /// **A braced definition** (#562): named, no family of sets and no function of numbers — a function of its
    /// arguments and of the frame its instance stands in, which the elaborator holds every one to
    /// (`parts::check`): its own unknowns determined by its own rows, its inputs held, and no row
    /// about its operands alone.  Solved flat as any component is.
    pub fn braced(&self) -> bool {
        self.name.is_some() && self.set.is_none() && self.number.is_none()
    }
}

/// **A set, written as the points that satisfy a predicate** (§6.21): `{ p | p distance(12mm)
/// c }`.  Making one adds nothing to the drawing; `q coincident S` is the body with `q` for
/// `p`, and `l tangent S` the body at a contact on `l` with its derivative along `l`
/// (`flatten::sets`).
#[derive(Clone, Debug)]
pub struct SetLit {
    /// The point the body is about — `p` — bound to the operand at each use.
    pub bound: Name,
    pub body: Vec<Stmt>,
    pub span: Span,
}

impl SetLit {
    /// The relation `st` states of how the set's own point lies along something, which no point
    /// does: neither word settles over one, and a document cannot give either another meaning.
    pub fn lies<'s>(&self, st: &'s Stmt) -> Option<&'s Written> {
        let StmtKind::Relation(r) = &st.kind else { return None };
        r.form.written().filter(|w| matches!(w.word.text.as_str(), "parallel" | "perpendicular")
            && w.ops.iter().any(|o| ref_text(o) == self.bound.text))
    }
}

impl ValueClaim {
    /// Whether it is over a set of faces (#993), `claim every b in S.faces: COND`.
    pub fn over_faces(&self) -> bool {
        self.text.strip_prefix("every").is_some_and(|rest| rest.starts_with(char::is_whitespace)
            && rest.trim_start().starts_with(|c: char| c.is_alphabetic() || c == '_'))
    }
}

/// `ball := { p | … }` — a set written in place, reading the names of the body it stands in.
#[derive(Clone, Debug)]
pub struct SetDecl {
    pub name: Name,
    pub lit: SetLit,
}

/// **A set whose members are faces** (§6.21, #993): `top := { a | a in part.faces; a parallel datum
/// }`, the faces `of` names — a solid's every face, those of a path, or another such set's — of
/// which every condition holds, each one a `when` could ask.  It draws nothing: read wherever a
/// path naming faces is, as the faces in it (`flatten::queries`).
#[derive(Clone, Debug)]
pub struct FaceSet {
    pub name: Name,
    /// The name each face has in the conditions.
    pub bound: Name,
    /// What `.faces` is written past.
    pub of: Ref,
    /// The body's other statements, each a condition as written, and where.
    pub conds: Vec<(String, Span)>,
    pub span: Span,
}

/// **A relation stated as its derivative** (§6.21): the flattener's twin of a set's body row for
/// a tangency — the row's rate as `point` moves (along a line's direction, or in a chart), the
/// geometry the use made moving with it and every other number of the row held.  `key` names the
/// use's derivative, one per tangency (one per chart direction of a tangency at a point); `made`
/// is the prefix the use's own geometry is made under, where it may make some.  Never written;
/// the references are the expansion's own.
#[derive(Clone, Debug)]
pub struct Along {
    pub point: Ref,
    pub toward: AlongBy,
    pub key: String,
    pub made: Option<String>,
}

/// What moves an `Along`'s point.
#[derive(Clone, Debug)]
pub enum AlongBy {
    /// `l tangent S`: the line's direction.
    Line(Ref),
    /// `S1 tangent(at: m) S2`: the `k`th of two directions solved for.
    Chart(u8),
}

/// **A relation word defined in the language** (§9.9): `a horizontal b := a level(v) b`, `flat
/// l := l perpendicular t`, `a above(d) b := b distance(d, along: v) a`.  Written at the top of
/// a file, as a component is; a statement writing the word is the body with the operands and the
/// parameters put in, expanded by the flattener where the statement stands
/// (`flatten::words`).
#[derive(Clone, Debug)]
pub struct WordDef {
    pub word: Name,
    /// `Infix` over two operands or `Prefix` over one, as the head is written.
    pub fixity: Fixity,
    /// The operands' names, in written order — what the body's references may name.
    pub operands: Vec<Name>,
    /// Each operand's interface, where the head types it (`s: Journal fitted(fit) h: Bore`,
    /// [0.217]): the use is held to it as a call is to a typed formal, and the body reads only
    /// what it declares.  `None` for an operand written bare.
    pub types: Vec<Option<Name>>,
    /// The parameters in the word's parentheses: numbers or selector words, given by label
    /// where the word is written (§4.1).
    pub params: Vec<Name>,
    /// What the word stands for, as written after `:=`: one relation, or a braced body of
    /// relations and the declarations they need (#103) — a fact about the two operands that takes
    /// several rows to state.
    pub body: Vec<Stmt>,
    pub span: Span,
    /// Which of the program's `modules` it was read from; `None` for one the document wrote.
    pub module: Option<usize>,
}

/// **A defined word, as the statement using it wrote it** (§9.9): carried on the relation its
/// body expands to, so a constraint is described in the word and not in its expansion.  The
/// operands (two of an infix word) are rescoped like any reference; the arguments are the
/// parentheses' text.
#[derive(Clone, Debug)]
pub struct Worded {
    pub word: String,
    pub ops: Vec<Ref>,
    /// `(d: 5mm)`, as written, or empty.
    pub args: String,
    /// The operands that are sets (§6.21), each by its place among the operands and as the
    /// statement wrote it — `ball` in `q coincident ball`, both in `gc tangent(at: m) pc`: no
    /// entity, so they stand outside `ops`, described by the name and never resolved.
    pub sets: Vec<(usize, String)>,
    /// The sets the relation was applied through, outermost first, each as its use wrote it
    /// (#212): `region`, then `tip` for a bound `p inside tip` states in `region`'s body.  No more
    /// of them than `Worded::THROUGH`.
    pub through: Vec<String>,
    /// Which of the relations laying a curve in the set it is, where its operand is a curve said
    /// to lie there whole (#1394, `score in plate.body.far`): each reads a point of the curve or
    /// its plane, where any other use of a set puts the point it names there.
    pub laid: Option<u32>,
    /// The word as the statement wrote it, where a fault in what it expanded to is said.
    pub span: Span,
}

impl Worded {
    /// How many of the sets a relation came through it holds: as many as name a region's term.
    pub const THROUGH: usize = 2;
}

#[derive(Clone, Debug)]
pub struct Formal {
    pub name: Name,
    pub ty: Ty,
    pub span: Span,
    /// The interface a `group` formal (or member) is typed by, as written — `Gear`, `spiral.Gear`
    /// — where it names one rather than the word `group` (§8.1 [0.84]).  `ty` is then `Group`,
    /// so everything that binds or reads a group reads this one; the interface is what the call
    /// is checked against and all the body may read through it.
    pub interface: Option<Name>,
    /// The plane formal a `point` formal is drawn in, `center: point in on` (§5 [0.95]): such a
    /// formal may be left out of a call, and the instance then owns a point of its own drawn
    /// there, `k.center`, as if its body began `center := point in on`.
    pub within: Option<Name>,
    /// A number's default, `advance: Length = 0mm` (#383): what a call that leaves the formal out
    /// gives it, where an unbound number would otherwise be an unknown of the drawing.
    pub default: Option<(String, Span)>,
    /// Written `f: frame` (#383): left out of a call, the instance's own frame declared bare —
    /// at rest, the world as an observer sees it.  A `plane` formal left out is still refused.
    pub frame: bool,
}

/// **A group's shape, named** (§8.1 [0.84]): `interface Gear { O: point, M: point, ax: line,
/// pitch: Length }`, written at the top of a file as a component is.  A formal typed by it
/// (`gear: Gear`) is a `group` formal the call must give every member to, each of its type —
/// a group or an instance, whatever else it carries — and the body may read through it only
/// what it declares.  Structural: nothing says it is a `Gear`, it only has to have one's members.
#[derive(Clone, Debug)]
pub struct Interface {
    pub name: Name,
    /// The members, each written as a formal is, `name: type`; a member may itself be typed by
    /// an interface (`cone: Cone`).
    pub members: Vec<Formal>,
    pub span: Span,
    /// Which of the program's `modules` it was read from; `None` for one the document wrote.
    pub module: Option<usize>,
}

/// The spec's §3.1 value types, plus the entity kinds this model actually has.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ty {
    Int,
    Scalar,
    Length,
    Angle,
    /// A named quantity ([0.244], #323): `Torque`, `Power`, `Flux` — a number of its dimension,
    /// checked as a `Length` is.  The table is `units::Quantity`'s.
    Quantity(Quantity),
    /// A side of a line — `left` or `right`, the words a statement pins a magnitude with (§9.2).
    /// Not a number: a component that must place a point either side of an axis takes one of
    /// these, where before it took a `Scalar` it multiplied by (issue #48, item 4), which put the
    /// unreadable idiom inside every helper instead of at the statement.
    Side,
    /// A named bundle of values and geometry aliases, or a component's layout instance.
    Group,
    /// A set (§6.21): one named (`S := { p | … }`), an instance of a set family
    /// (`std.sets.Cone(…)`) or one written in place.  Not a group: a group formal refuses a set and
    /// this a group, so a set handed where members are read is said at the call (#191).
    Set,
    /// **Any path** (#251): a line, an arc, a circle, a spline or a curve, or a curve traced in
    /// space (#363 S1) — what a point runs along and a tangent is taken at. An entity formal whose
    /// words are settled by the kind of the actual, as every entity formal's are; refused at the
    /// call when the actual runs along nothing (E103, `program::paths`).
    Path,
    Ent(EntKind),
}

/// The words the types other than an entity kind are written as — one table, read both ways.
const TYPE_WORDS: [(&str, Ty); 8] = [
    ("Int", Ty::Int),
    ("Scalar", Ty::Scalar),
    ("Length", Ty::Length),
    ("Angle", Ty::Angle),
    ("Side", Ty::Side),
    ("group", Ty::Group),
    ("set", Ty::Set),
    ("path", Ty::Path),
];

impl Ty {
    /// The word a type is written as.  One table: a formal's type, a curve family's, and the
    /// colouring of the word are the same question, and a second copy of the list would be a
    /// second answer the moment a type is added.
    pub fn parse(s: &str) -> Option<Ty> {
        match TYPE_WORDS.iter().find(|(w, _)| *w == s) {
            Some(&(_, ty)) => Some(ty),
            None if Quantity::parse(s).is_some() => Quantity::parse(s).map(Ty::Quantity),
            // a frame formal takes a plane as well as a frame declared bare: one kind (#383)
            None if s.eq_ignore_ascii_case("frame") => Some(Ty::Ent(EntKind::Frame)),
            None => Some(Ty::Ent(EntKind::parse(&s.to_lowercase())?)),
        }
    }

    /// The word `parse` reads a type from, by the same table (`None` for an entity kind).
    pub fn word(self) -> Option<&'static str> {
        if let Ty::Quantity(q) = self {
            return Some(q.word());
        }
        TYPE_WORDS.iter().find(|(_, ty)| *ty == self).map(|&(w, _)| w)
    }

    /// The number type of a dimension (`units.rs`), `None` for one no type names
    /// (`Length·Angle^-1`).
    pub fn of_dim(d: crate::units::Dim) -> Option<Ty> {
        match d {
            d if d.is_scalar() => Some(Ty::Scalar),
            d if d == crate::units::Dim::LENGTH => Some(Ty::Length),
            d if d == crate::units::Dim::ANGLE => Some(Ty::Angle),
            _ => Quantity::of_dim(d).map(Ty::Quantity),
        }
    }

    /// What a formal declared this way *is* (`units.rs`) — the same table one question further
    /// on, and here for `parse`'s reason: a second copy of the list would be a second answer the
    /// moment a type is added.  `Length`, `Angle` and a quantity name dimensions; `Int` and
    /// `Scalar` are plain numbers, and an entity formal is not a number at all.
    pub fn dim(self) -> crate::units::Dim {
        match self {
            Ty::Length => crate::units::Dim::LENGTH,
            Ty::Angle => crate::units::Dim::ANGLE,
            Ty::Quantity(q) => q.dim(),
            Ty::Int | Ty::Scalar | Ty::Side | Ty::Group | Ty::Set | Ty::Ent(_) | Ty::Path => {
                crate::units::Dim::SCALAR
            }
        }
    }

    /// Whether a formal of this type is a number — bound to one, or an unknown where left unbound.
    pub fn number(self) -> bool {
        matches!(self, Ty::Int | Ty::Scalar | Ty::Length | Ty::Angle | Ty::Quantity(_))
    }
}

#[derive(Clone, Debug)]
pub struct Stmt {
    pub id: StmtId,
    pub kind: StmtKind,
    pub span: Span,
    /// How this statement's text is spelled — whole line, or one part of a chain's.  The parser
    /// knows it while it is desugaring, so it is recorded rather than sniffed back out of the
    /// characters later.
    pub chained: Chained,
}

impl Stmt {
    /// Whether this is a reading at an instant, `sec := side at v`.
    pub fn reads_at(&self) -> bool {
        matches!(&self.kind, StmtKind::Decl(d) if d.carried.is_some())
    }
}

/// The word of a corner between two named elements (#35), `l1 -> l2`: the marker itself, which no
/// file can define.
pub(crate) const MARKER: &str = "->";

/// How a desugared statement belongs to its written chain. Editors use this to
/// remove a relation without leaving an invalid joint or prefix.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Chained {
    /// A statement of its own, occupying its whole line.
    #[default]
    No,
    /// The declaration a link makes — a fragment of a line others share, which is why deleting
    /// a chained entity is refused rather than half-done.
    Link,
    /// **What another statement writes in place** (#103, #737, #745): a set, a call or a face
    /// written where a name could stand — `solid(std.solids.Prism(face(a, b, c), …))`, `q inside
    /// { p | … }` — made a statement of its own under a key the source cannot write, read by its
    /// host as a name.  The host is the statement whose text holds it: a solid's, a relation's,
    /// or the call a face is an argument of.  Its text is a fragment of the host's, so deleting
    /// it alone is refused, as a link's is; a reader asks this, and never the key's spelling.
    InPlace(StmtId),
    /// A unary word standing before a link: `horizontal line …`.
    Prefix,
    /// A worded joint that also threads: `… -> tangent …`.  Doomed, it steps down to the bare
    /// corner `->` — the claim goes, and the corner stays.
    Joint,
    /// A worded joint that does not thread — an infix relation between two links, `… equal …`.
    /// Its span was chosen at desugar time to be deletable (the word, plus a terminal name-link
    /// a deletion must take with it); doomed, the span becomes a statement break.
    Infix,
    /// A worded joint no splice can remove: it stands unthreaded in a chain that closes, where
    /// a break would re-aim the `close` at another link.  Deleting it is refused, the link's
    /// own bargain.
    Stuck,
    /// One word in a multiword joint. Deleting the last word applies `fall` to the
    /// whole joint; otherwise only this member is removed.
    Member { of: Span, fall: Fall, out_of: u32 },
    /// The joint before `close`, which seals a loop.
    Close,
}

/// What a joint's *only* word's doom is — the spelling a whole run of words falls back to
/// when every one of them is doomed at once, carried by each `Chained::Member`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fall {
    /// threaded: the corner outlives its words
    Joint,
    /// unthreaded: the words were the statement, and a break takes their place
    Infix,
    /// unthreaded in a chain that closes: no break is safe, so the whole is refused
    Stuck,
    /// the loop-sealing joint: `-> close` outlives its words
    Close,
}

impl Chained {
    /// Whether this is a worded joint that threads, `-> tangent`: two links meeting at a corner,
    /// and what the word says of them there.
    pub fn threads(self) -> bool {
        matches!(self, Chained::Joint | Chained::Close
            | Chained::Member { fall: Fall::Joint | Fall::Close, .. })
    }
}

impl From<Fall> for Chained {
    fn from(f: Fall) -> Chained {
        match f {
            Fall::Joint => Chained::Joint,
            Fall::Infix => Chained::Infix,
            Fall::Stuck => Chained::Stuck,
            Fall::Close => Chained::Close,
        }
    }
}

#[derive(Clone, Debug)]
pub enum StmtKind {
    Decl(Decl),
    /// A named traversal of the geometry declared by a chain expression.
    Chain(NamedChain),
    Relation(Relation),
    /// A recorded root choice under a key no triple of points spells — `branch(ppp:3|4|5, 1)`
    /// — kept verbatim so a document never silently loses one.  A choice that *is* a triple is
    /// written `ccw(a, b, c)`, a relation like any other (`CKind::Ccw`).
    Branch(Branch),
    /// `t := Tooth(root, tip, slot: 360 / N)` — a component, elaborated in place.
    Instance(Instance),
    /// `R := m * N / 2` — a number worked out while elaborating, never an unknown.
    Param(ParamDecl),
    /// `dims := {bore: 16mm, axis: datum}` — named values, without new geometry.
    Group(GroupDecl),
    /// `repeat`, `cycle` — see `Block`.
    Block(Block),
    /// A body operation (§6.9): `cut` subtracts, `union` unites, `common` intersects.
    /// Relations are folded into the stock body after declarations are built.
    SolidRel(SolidRel),
    /// `claim every crank.theta in (0deg, 360deg): { … }` — the claims in the body, judged as the
    /// drawing runs along one of its own free variables (§9.8).  Structure-class: it says how the
    /// claims inside it are judged and asserts nothing itself.
    ClaimOver(ClaimOver),
    /// `unit mm` — what the document's numbers are in (spec §3.3).  A bare number in a `Length`
    /// slot is that unit, and a suffixed literal converts to it; a document that says nothing is
    /// in **millimetres** ([0.93]), exactly as if it said `unit mm`.
    Unit(Name),
    /// `ball := { p | p distance(12mm) c }` — a set (§6.21), see `SetLit`.
    Set(SetDecl),
    /// `rope minimizes integral(p.y over p)` — an energy over a curve (#121): the curve takes
    /// the shape that makes it stationary.
    Minimize(Minimize),
    /// `least L`: the declared unknown `L` is as small as the drawing lets it be (§9.13, #74).
    Least(Name),
    /// `distance(p, f1) + distance(p, f2) <= 10mm` — a bound on an expression of measurements
    /// (§6.21, #183 F3), see `Measured`.
    Measured(Measured),
    /// `scenario lift { fixed arm.base … }` — a load case (#510 P4), see `Scenario`.  Its name
    /// is a scenario's, apart from the body's names: it declares nothing the drawing reads.
    Scenario(Scenario),
    /// `arm := beam(span, A: …) of steel` — a frame's members (#510 S0), see `BeamDecl`.  Its
    /// name is the drawing's, read by a scenario; it adds nothing the solve reads.
    Beam(BeamDecl),
    /// `claim torque >= 2Nm` — a claim over the document's values (#596), see `ValueClaim`.
    ValueClaim(ValueClaim),
    /// `top := { a | a in part.faces; … }` (#993).
    Faces(FaceSet),
}

impl StmtKind {
    /// The name a statement defines in its body — a declaration, a chain, an instance, a value or
    /// a group — and so the one no other name there may take.
    pub fn bound_name(&self) -> Option<&Name> {
        match self {
            StmtKind::Decl(d) => Some(d.name.key()),
            StmtKind::Chain(c) => Some(c.name.key()),
            StmtKind::Instance(i) => Some(&i.name),
            StmtKind::Param(d) => Some(&d.name),
            StmtKind::Group(g) => Some(&g.name),
            StmtKind::Set(d) => Some(&d.name),
            StmtKind::Faces(d) => Some(&d.name),
            StmtKind::Beam(b) => Some(&b.name),
            StmtKind::Relation(_) | StmtKind::Branch(_) | StmtKind::Block(_)
            | StmtKind::SolidRel(_) | StmtKind::ClaimOver(_) | StmtKind::Unit(_)
            | StmtKind::Minimize(_) | StmtKind::Measured(_) | StmtKind::Scenario(_)
            | StmtKind::ValueClaim(_) | StmtKind::Least(_) => None,
        }
    }
}

/// `profile := line -> line -> line -> close`. The links remain declarations of the
/// enclosing scope; this value groups their traversal without copying their geometry.
#[derive(Clone, Debug)]
pub struct NamedChain {
    pub annotations: crate::semantics::Annotations,
    pub name: DeclName,
    pub links: Vec<Ref>,
    pub closed: bool,
}

/// `k minimizes TERM + TERM …` (or `maximizes`): a sum of integrals along the curve `k`, each
/// with a constant coefficient (#121).  A statement of what the curve is, not an instruction: its
/// shape is stationary for the energy, and that the stationary shape is the extremum the word
/// names is judged, as a claim is (`Diagnosis::extrema`).
#[derive(Clone, Debug)]
pub struct Minimize {
    pub curve: Ref,
    pub maximize: bool,
    pub terms: Vec<Integral>,
    pub span: Span,
}

/// `c * integral(EXPR over p)`, `… over (p, t)` or `… over (p, t, kappa)`: `EXPR` read at the point
/// `p` running along the statement's curve (and `t`, its unit tangent there, and `kappa`, its
/// curvature), weighted by arc length.
#[derive(Clone, Debug)]
pub struct Integral {
    pub coef: f64,
    pub point: Name,
    pub tangent: Option<Name>,
    pub curvature: Option<Name>,
    pub body: String,
    pub body_span: Span,
    pub span: Span,
}

/// `claim every NAME in (a, b): …`, or `every NAME in (a, b): …`, whose bounds the drawing's
/// free numbers move to meet (#74): one statement, or a block of them, all along what runs (#1924).
#[derive(Clone, Debug)]
pub struct ClaimOver {
    /// Whether `claim` was written: its body is judged.  `every t: …` without it states limits,
    /// each a relation carrying the stretch (`Relation::over`), and the block is walked away.
    pub claimed: bool,
    pub formal: Ref,
    pub from: Arg,
    pub to: Arg,
    /// Written `claim every t: …`, with no interval: a declared parameter's own, which the
    /// flattener writes into `from` and `to` (#633).
    pub declared: bool,
    pub body: Vec<Stmt>,
    /// The claims over measurements in the body, by their places in
    /// `Expansion::measured_claims`: the flattener's, which takes them out of `body`.
    pub measured: Vec<u32>,
    pub span: Span,
}

impl ClaimOver {
    /// The stretch each bound of the body is a limit all along.
    pub fn stretch(&self) -> Stretch {
        Stretch { formal: self.formal.clone(), from: self.from.clone(), to: self.to.clone(),
                  span: self.span }
    }
}

/// **The stretch a bound is a limit all along** (§9.6, #74): `every t: m distance(>= 3mm) g`,
/// over a declared parameter's own interval or the part of it written.
#[derive(Clone, Debug)]
pub struct Stretch {
    pub formal: Ref,
    pub from: Arg,
    pub to: Arg,
    pub span: Span,
}

/// `claim torque >= 2Nm`, `claim 2 * ratio == 32` — **a claim over values** (#596): a
/// comparison of the numbers a document names, worked out while elaborating as a `when`'s
/// condition is, so it is judged before there is a solve — a theorem or refuted, never consuming
/// — and may read no unknown of the drawing.  `text` is the comparison as written, after `claim`.
#[derive(Clone, Debug)]
pub struct ValueClaim {
    pub text: String,
    pub span: Span,
}

/// A body operation (§6.9): `cut` subtracts, `union` unites, `common` intersects.
/// Relations are folded into the stock body after declarations are built.
#[derive(Clone, Debug)]
pub struct SolidRel {
    pub word: BodyWord,
    pub what: Ref,
    pub body: Ref,
    pub span: Span,
}

#[derive(Clone, Debug)]
pub struct Instance {
    pub annotations: crate::semantics::Annotations,
    /// A written instance name, or a private `#i…` key for an unnamed call.
    pub name: Name,
    pub component: Name,
    pub args: Vec<InstArg>,
    pub span: Span,
    /// The view the instance is drawn in — `t := Tooth(…) in top` (§6.7): every point-bearing
    /// declaration its expansion makes joins the plane, the block's rule over the statements
    /// one statement stands for.  Carried into the expansion by the flattener
    /// (`Stamps::plane`), never resolved here.
    pub membership: Membership,
    /// `t2 := Throw(…) class phantom` — every declaration the expansion makes carries these
    /// classes under its own (§13.2), the way `in` puts the whole instance in a view.
    pub class: Classes,
    /// `left := Cover(…) mirrored(front)` (#578): the instance is its binding reflected in one of
    /// its body's own datum planes.  `None` for every other call.
    pub mirror: Option<Mirrored>,
}

/// **A mirrored placement** (#578): the trailer `mirrored(front)`, `mirrored(top)` or
/// `mirrored(side)`, naming one of the body's own datum planes by its word — the three differ by
/// a half-turn, so the body's own plane says which hand is meant in the body's terms.
#[derive(Clone, Debug, PartialEq)]
pub struct Mirrored {
    pub plane: Name,
    /// The whole trailer, `mirrored(front)`.
    pub span: Span,
}

impl Mirrored {
    /// The words a mirrored placement names its plane by.
    pub const PLANES: [&'static str; 3] = ["side", "front", "top"];

    /// The axis of the frame the instance stands in its image reverses, the one square to the
    /// plane: 0 its `x` (the mirror in `side`), 1 its `y` (`front`), 2 its `z` (`top`).
    pub fn axis(&self) -> Option<u8> {
        Self::PLANES.iter().position(|w| *w == self.plane.text).map(|k| k as u8)
    }
}

impl Instance {
    /// Where the call writes the number it gives `formal` — `r: 25`'s `25`, or the name `r: w`
    /// reads (#143) — what a dimension reading the formal is drawn and edited at.
    pub fn given(&self, formal: &str) -> Option<Span> {
        self.args.iter().find_map(|a| match (&a.label, &a.value) {
            // a call of a function written out (#825): longer than what the source holds, which
            // is what stands past the label
            (Some(l), InstVal::Expr(t)) if l.text == formal && t.contains(crate::expr::AS) => {
                Some(Span::new(l.span.hi as usize + 1, a.span.hi as usize))
            }
            (Some(l), InstVal::Expr(t)) if l.text == formal => {
                Some(Span::new(a.span.hi as usize - t.len(), a.span.hi as usize))
            }
            (Some(l), InstVal::Ref(r)) if l.text == formal => Some(r.span),
            _ => None,
        })
    }
}

#[derive(Clone, Debug)]
pub struct InstArg {
    pub label: Option<Name>,
    /// An entity argument binds by aliasing; a value argument is a number worked out here.
    pub value: InstVal,
    pub span: Span,
}

#[derive(Clone, Debug)]
pub enum InstVal {
    Ref(Ref),
    /// An expression over the enclosing component's own parameters, evaluated while elaborating.
    Expr(String),
    /// A group written in place as a group's member, `{bore: 16mm, axis: datum}`: its members
    /// are the outer group's under the member's name (`dims.cyl.bore`), and the member is a
    /// group a call may be given (`Part(dims.cyl)`).  Only a group's member may be one.
    Group(Vec<InstArg>),
    /// `beta: hint(15deg)` — the formal left unbound, so an unknown of the drawing as any
    /// unbound numeric formal is, and its solve begun at this number, which a solve writes back
    /// at the span.  Only a call's argument.
    Hint(String, Span),
}

/// Whether a group's members are a list's items (`holes := [(0, 0), (4, 2)]`, §12.10): each
/// labelled by its place, `0`, `1`, …, a label the source cannot write.  An empty group is a
/// group, and an empty list one whose one member is `NO_ITEMS`.
pub fn is_list(fields: &[InstArg]) -> bool {
    let labelled = |f: &InstArg, by: &str| f.label.as_ref().is_some_and(|l| l.text == by);
    match fields {
        [] => false,
        [f] if labelled(f, NO_ITEMS) => true,
        _ => fields.iter().enumerate().all(|(k, f)| labelled(f, &k.to_string())),
    }
}

/// The one member of a list written with no items, `pins := []` (#1851): a label no source can
/// write, standing where the items would, so an empty list is known for one wherever the numbers
/// of a group go — a member of another, a formal's, an import's, an item's — and is told from a
/// name for nothing and from an empty group.
pub const NO_ITEMS: &str = "#empty";

/// A number defined by name: `w := 60`, a value worked out while elaborating, or — under the
/// word `param` — one of the document's **inputs** (§6.3): `param bore: Length := 50mm`, which a
/// host may give another value, or `param beta: Angle hint(30deg)`, which nothing binds and is
/// therefore an unknown of the solve, as a component's unbound formal is.
#[derive(Clone, Debug)]
pub struct ParamDecl {
    pub name: Name,
    /// The value after `:=`; empty for an input nothing binds.
    pub text: String,
    /// Where the value is; for an unbound input, the empty span after the declaration's type.
    pub span: Span,
    /// `Some` under the word `param`.
    pub input: Option<Input>,
}

/// What `param` adds to a definition: its declared type and, for one nothing binds, its seed.
#[derive(Clone, Debug)]
pub struct Input {
    pub ty: Option<Ty>,
    /// `hint(30deg)`: the seed's text and span, only on an input nothing binds.
    pub seed: Option<(String, Span)>,
    /// `over (0deg, 360deg)` (#391 S1): a **parameter axis**, a number that runs over the
    /// interval rather than one the solve answers for — the two ends' text as written, and where
    /// the word `over` stands.
    pub over: Option<Over>,
}

/// The interval a declared parameter runs over (`param t: Angle over (a, b)`, #391 S1).
#[derive(Clone, Debug)]
pub struct Over {
    pub from: (String, Span),
    pub to: (String, Span),
    /// The word `over`.
    pub span: Span,
}

impl ParamDecl {
    /// Whether the definition gives the name a value — every plain definition does; an input
    /// may not, and is then an unknown (or, running `over` an interval, a parameter axis).
    pub fn bound(&self) -> bool {
        !self.text.is_empty()
    }

    /// The interval a parameter axis runs over (#391 S1), where the declaration says `over`.
    pub fn over(&self) -> Option<&Over> {
        self.input.as_ref().and_then(|i| i.over.as_ref())
    }
}

#[derive(Clone, Debug)]
pub struct GroupDecl {
    pub name: Name,
    pub fields: Vec<InstArg>,
    /// `steel := material(E: 200GPa, nu: 0.3)` (#510 P3): a group whose members are a
    /// material's properties, checked as such and stated as a model value
    /// (`Sketch::materials`) — where the word `material` stands.  `None` for a plain group.
    pub material: Option<Span>,
}

/// Repetition.  Three constructs and three meanings (spec §12): an open array, a closed one, and
/// a ring — a closed one whose copies are one another's turns (issue #96).  And a fourth, which
/// repeats nothing: `when COND { … }`, the body made once or not at all (§12.5, #210).
#[derive(Clone, Debug)]
pub struct Block {
    pub kind: BlockKind,
    /// How many, as an expression over the enclosing parameters; a `when`'s condition.  Empty
    /// where the block runs over a named chain's edges (`over`), whose count is the chain's own.
    pub count: String,
    /// Where `count` is written, for what is said about it.
    pub head: Span,
    /// `repeat e in rack.profile { … }` — one copy per edge of a named chain, in traversal order,
    /// with `e` naming that copy's edge (§6.6, §12).  A list a name stands for (`repeat h in
    /// holes`) is written so too, and told from a chain where the block is walked.
    pub over: Option<EdgesOf>,
    /// `repeat h in [(0mm, 0mm), (12mm, 4mm)] { … }` — one copy per item of a list written in
    /// place, `h` that copy's item (§12.10).
    pub items: Option<Items>,
    /// `as i` — the index, available to every expression inside.
    pub binder: Option<Name>,
    pub body: Vec<Stmt>,
    /// The body's trailing open joint, where its last chain ends mid-joint: the chain threads
    /// onto the next copy (issue #38).
    pub joint: Option<OpenJoint>,
    /// A ring's centre, `ring N about C`: a point, or an axis (§12.3).  `None` for the others.
    pub about: Option<Ref>,
    /// Where a ring's body reads its own index — E015, said by the flattener: every copy is the
    /// representative turned, so there is nothing an index could vary.
    pub index_reads: Vec<Span>,
    pub span: Span,
    /// `sec := prof mapped(from -> a, to -> b) in n` (#357): a face carried whole, written as
    /// the definition it is and walked as a `cycle` over the face's loop (`over`, the copies'
    /// name one the source cannot write) that makes no copies — the flattener builds the image
    /// instead (`flatten::image`).  `None` for every block written as one.
    pub image: Option<FaceImage>,
}

/// A list written in place as what a block runs over (`Block::items`): the name each copy calls
/// its item, and the items, labelled by place as a list's members are (`0`, `1`, …).
#[derive(Clone, Debug)]
pub struct Items {
    pub var: Name,
    pub list: Vec<InstArg>,
}

/// What a face carried by a map is (`Block::image`, #357): the image's name, the word and its
/// pairs as written (each `from -> a` two unlabelled references, as a point's map reads them),
/// and the plane the image is drawn in.
#[derive(Clone, Debug)]
pub struct FaceImage {
    pub name: Name,
    pub word: Name,
    pub args: Vec<OpArg>,
    pub plane: Ref,
}

/// What a block runs over when it runs over a chain: the name each copy calls its edge, and the
/// chain as written.  The chain is resolved by the flattener in the scope the block stands in,
/// so it may be reached through an instance or a formal (`refs.pinion.profile`).  A face's walk
/// is one too (`repeat e in f`, #243 L8): its edges in order.
#[derive(Clone, Debug)]
pub struct EdgesOf {
    pub var: Name,
    pub chain: Ref,
    /// Further walks run **in step** with the first, a link of each in every copy: `cycle (ea,
    /// eb) in (a, b)` pairs two faces' edges link by link (#243 L8).  Empty for one walk.
    pub zip: Vec<(Name, Ref)>,
}

impl EdgesOf {
    /// Every walk the block runs over, the first one's first: each copy's name for its link,
    /// and the chain or face as written.
    pub fn walks(&self) -> impl Iterator<Item = (&Name, &Ref)> {
        std::iter::once((&self.var, &self.chain)).chain(self.zip.iter().map(|(v, c)| (v, c)))
    }
}

/// A block body that ends mid-joint — `cycle N { length(d) line -> angle(a) }` — threads its
/// chain onto the **next copy's** first link: every copy states the joint in a `cycle` or a
/// (the wrap seals the loop), and all but the last do in a `repeat`, whose final corner
/// is simply not stated.  Everything here is computed at parse time, where both links are
/// declarations of the body's own; what the flattener adds is only *which* copies.
#[derive(Clone, Debug)]
pub struct OpenJoint {
    /// The relations the joint states, one statement per word, desugared exactly as an
    /// in-chain joint's are — the right operand spelled `next.<first link>`, which the
    /// flattener's own `next` arm resolves per pair of copies.
    pub stmts: Vec<Stmt>,
    /// The words as written, for the printer — the statements above hold refs no source says.
    pub words: Vec<(String, Vec<OpArg>, Span)>,
    /// The chain's last link, whose exit the joint threads.
    pub last: OpenSide,
    /// The chain's first link, whose entry the next copy is entered by.
    pub first: OpenSide,
    /// Which side's slot names the shared point in the source.  At most one may (§6.6) — the
    /// parser refuses both, and this is that refusal carried as a fact rather than a pair of
    /// booleans a reader must remember cannot both be set.
    pub named: OpenNamed,
    /// The joint's own text — the marker through the last word — for errors about it.
    pub span: Span,
    /// The joint is a corner round (#576): its statements mint the arc joining the two copies,
    /// and there is no weld — each line ends at a point of its own, the arc's.
    pub round: bool,
}

/// Which of an open joint's sides declares the shared point.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OpenNamed {
    /// Neither: the chain mints it, on the earlier-built side.
    Neither,
    /// The first link's entry names it (`line s(p) ->` — the point is the next copy's `p`).
    First,
    /// The last link's exit names it.
    Last,
}

/// One side of an open joint: enough to find the link's declaration in a copy's expansion and
/// state the weld there.
#[derive(Clone, Debug)]
pub struct OpenSide {
    /// The id of the link's declaration statement — the same id in every copy; the copy's
    /// instance path is what tells the clones apart.
    pub stmt: StmtId,
    pub kind: EntKind,
    /// Which child slot the thread fills — exit for the last link, entry for the first.
    pub slot: usize,
    /// The point where the chain crosses this side, body-relative: the slot's declared
    /// reference, or the dotted boundary path the mint would use (`<key>.p1`).  What the
    /// *other* side's slot is filled with, under `next.`/`prev.`.
    pub boundary: Ref,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BlockKind {
    /// N copies, and no relation between them.  `next`/`prev` are not in scope.
    Repeat,
    /// N copies that close: `next` is instance (i+1) mod N, `prev` is (i-1) mod N.
    Cycle,
    /// N copies that close and are one another's turns about a centre (§12.3): solved over the
    /// first, the representative, the others worked out from it (`model::Turn`).
    Ring,
    /// No copies: the body made once where its condition holds and not at all where it does not
    /// (#210), decided at flattening over the numbers in scope.  No index and no prefix, so what
    /// it declares is named as if written beside it.
    When,
}

impl BlockKind {
    /// Whether the copies close: `next` wraps, and a trailing open joint's last pair is the
    /// loop's closure.  `repeat` alone does not — the one rule, read wherever a pair or a
    /// sibling reference asks it, so the joint's statements and its welds cannot disagree on
    /// which pairs exist.
    pub fn wraps(self) -> bool {
        matches!(self, BlockKind::Cycle | BlockKind::Ring)
    }
}

impl Block {
    /// The statements the block holds: its body's, and its trailing joint's — stated once, so
    /// a walker over the program cannot forget the joint's.
    pub fn stmts(&self) -> impl Iterator<Item = &Stmt> {
        self.body.iter().chain(self.joint.iter().flat_map(|j| j.stmts.iter()))
    }
}

/// Name visibility and writeback eligibility. All three forms resolve.
///
/// | Form | Displayed | Writable |
/// |---|---|---|
/// | Written (`l0`) | yes | yes |
/// | Copy (`#3.0.p`) | yes | no |
/// | No (`#a41`) | no | no |
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Named {
    /// The source wrote the name, and every prefix in front of it is a component instance's own
    /// name — so the whole dotted path is one a statement may be written with.
    #[default]
    Written,
    /// The source wrote the name, but a `cycle` or a `repeat` stands between: the flattener
    /// spells each copy `#3.0.p`, which says *which* copy — what a window shows and a selection
    /// is kept on, and stable, being the statement's id — and which carries a `#` no tokenizer
    /// will give back.
    Copy,
    /// The source wrote no name.  The parser minted a key — `#a` and the declaration's own
    /// offset — which resolves and is nothing else: not shown, not selected on, not written.
    No,
}

impl Named {
    /// Whether the source calls the thing this: an identity to publish, show and select by.
    pub fn shown(self) -> bool {
        self != Named::No
    }

    /// Whether a statement may be *written* with it.  Strictly narrower than `shown`, and a
    /// block's copy is the whole of the difference.
    pub fn writable(self) -> bool {
        self == Named::Written
    }
}

/// Where a hidden point a set is read at starts (`flatten::sets::probe`, and the points a `some`
/// binds): the plastic number's powers, so it stands in no special place of a drawing.
pub(crate) const PROBE_SEED: [f64; 3] = [0.7548776662, 0.5698402910, 0.4301597090];

/// A resolution key paired with its display and writeback eligibility.
/// Preserve the variant when prefixing names during expansion.
#[derive(Clone, Debug)]
pub enum DeclName {
    /// The source wrote it, and every prefix the flattener put in front is a component
    /// instance's own name — so the whole dotted path is one a statement may be written with.
    Written(Name),
    /// The source wrote it, but a `cycle` or a `repeat` stands between: the flattener spells
    /// each copy `#3.0.p`, which says *which* copy — shown, selected by — and which carries a
    /// `#` no tokenizer will give back.
    Copy(Name),
    /// The source wrote none.  A minted resolution key — `#a` and the declaration's own offset,
    /// prefixed like any name when a block or a component encloses it — which resolves and is
    /// nothing else: not shown, not written, its span empty at the point a real name would go.
    Key(Name),
}

impl DeclName {
    /// What this declaration **resolves** by — every declaration has one, and a chain's corner
    /// welds by it.  Whether it is also what the source *calls* the thing is `shown`'s question,
    /// so a key must never reach the source, a report, or a reader's eye.
    pub fn key(&self) -> &Name {
        match self {
            DeclName::Written(n) | DeclName::Copy(n) | DeclName::Key(n) => n,
        }
    }

    /// What the source calls the thing, where it calls it anything — shown, published, selected
    /// by.  `None` for an anonymous declaration, whose key is nobody's to see.
    pub fn shown(&self) -> Option<&Name> {
        match self {
            DeclName::Written(n) | DeclName::Copy(n) => Some(n),
            DeclName::Key(_) => None,
        }
    }

    /// The narrower one: a name a statement may be **written** with.  A block's copy is shown
    /// and refused here, which is the whole difference between the two questions.
    pub fn written(&self) -> Option<&Name> {
        match self {
            DeclName::Written(n) => Some(n),
            _ => None,
        }
    }

    /// Where the name stands — or, an empty span, where one *would* go (`hint_span`'s device),
    /// which is where `edit::reconcile` splices a minted name.
    pub fn span(&self) -> Span {
        self.key().span
    }

    /// The three-question answer alone, which is `SourceMap::bind`'s vocabulary.
    pub fn named(&self) -> Named {
        match self {
            DeclName::Written(_) => Named::Written,
            DeclName::Copy(_) => Named::Copy,
            DeclName::Key(_) => Named::No,
        }
    }

    /// The same name under the prefix the flattener is putting on the front: an instance's own
    /// name keeps a written name writable, and a block's id (`copies`) makes any shown name one
    /// copy's.  A key stays a key — prefixed all the same, since two copies of one block hold
    /// two entities the resolver must tell apart.
    pub fn prefixed(&self, text: String, copies: bool) -> DeclName {
        let n = Name { text, span: self.span() };
        match self {
            DeclName::Key(_) => DeclName::Key(n),
            DeclName::Written(_) if !copies => DeclName::Written(n),
            _ => DeclName::Copy(n),
        }
    }
}

/// One weight of a rational spline: its value, and its text where it was written as an expression
/// (`(1 + sqrt(2)) / 3`), worked out during expansion against the scope's values and `None` from
/// then on, as a seed's is.
#[derive(Clone, Debug, PartialEq)]
pub struct Weight {
    pub value: f64,
    pub text: Option<String>,
    pub span: Span,
}

/// `p0 := point hint((0, 0))`, `c0 := circle(center: p2) hint(r: 25)`,
/// `spline s0(p3, p4, p5, p6) knots [...]`.
#[derive(Clone, Debug)]
pub struct Decl {
    pub annotations: crate::semantics::Annotations,
    pub kind: EntKind,
    /// The name **and what it is** — see `DeclName`.  Written where it is known first-hand and
    /// nowhere else: the parser either took an identifier or declined to (minting a key), and
    /// the flattener knows whether the prefix it is putting on the front is an instance's own
    /// name or a block's id.
    pub name: DeclName,
    /// One per `Child`/`List` field of `EntKind::fields`, in that order; a `List` field holds as
    /// many as were written.  Empty throughout — `l := line` — is the anonymous form: the kind's
    /// children are minted, unnamed, and reached as `l.p1`.
    pub children: Vec<Vec<Kid>>,
    /// One per `Scalar` field — the entity's seed, and hint-class.
    pub seed: Vec<f64>,
    /// The same, as written, where it was written as an expression over the enclosing component's
    /// parameters (`circle root(center: c, r: Rr)`).  Worked out during expansion and `None` from
    /// then on, so a printed program only ever carries numbers.
    pub seed_text: Vec<Option<String>>,
    /// Seed spans for writeback without reprinting. Empty for declarations built
    /// rather than parsed; expression seeds retain their text.
    pub seed_spans: Vec<Span>,
    /// The written hint clause, or its insertion point when absent.
    /// `None` marks synthetic declarations whose hints cannot be edited in source.
    pub hint_span: Option<Span>,
    /// Document data no solve moves, so not a seed and never written back.
    pub knots: Option<Vec<f64>>,
    /// A rational spline's weights, one per control point (`weights [1, w, w, 1]`): document data
    /// like the knots, each written as a number or an expression over the scope's values.
    pub weights: Option<Vec<Weight>>,
    /// A curve: what it is a curve *of* (§6.5).  `None` for every other kind.
    pub curve: Option<CurveSpec>,
    /// A **computed** point, `p := point(x: xexpr, y: yexpr)` (§6.5): its coordinates are
    /// expressions over the component's formals and params, and no constraint places it.  The
    /// brackets say what the thing is made of, and this one is made of a formula — text, like a
    /// dimension's.  It is drawn only as a curve: a component with one is traced, never
    /// instantiated on the sheet.  `None` for every placed declaration.
    pub computed: Option<[(String, Span); 2]>,
    /// The classes it carries, in written order: `l := line(a, b) class ghost heavy`.
    /// Presentation, and nothing the core computes reads it (spec §14).
    pub class: Classes,
    /// Where `class …` sits in the source, so a toggle rewrites the words and not the statement
    /// around them.  An *empty* span at the point one would be written when there is none.
    pub class_span: Span,
    /// A seed named *geometrically* rather than by coordinates: `hint(at: t)`,
    /// `hint(at: c.center)`, `hint(at: c, bearing: u + phase)`.  What it may name is the
    /// elaborator's question.
    pub seed_at: Option<AtRef>,
    /// The geometry the seed texts read (§6.4), each dotted name as written beside the absolute
    /// name of the entity it resolved to — filled by the flattener, read by the build, since an
    /// absolute name (`side.#282.0.small`) is not one the expression language can spell.
    pub seed_names: Vec<(String, String)>,
    /// How a solid is swept (§6.9): a prism along the plane's normal, a revolution about a line
    /// in it, or a body over other solids.  `None` for every other kind.
    pub sweep: Option<Sweep>,
    /// The frame a reading of a motion is seen from (#383): `envelope(tool over t in (a, b), under:
    /// f, seen_from: g)`, a meshing's and a swept or placed solid's — what `motion(f, relative_to:
    /// g)` was, said where it is read.  `None` for every other declaration, and for a reading from
    /// the world.
    pub seen_from: Option<Ref>,
    /// A source surface's angular span, an envelope's roll interval or a meshing's phase
    /// interval, and what the declaration says besides (a planar envelope's side, a meshing's
    /// ease).
    pub angular_span: Option<AngularSpan>,
    /// The plane this declaration's points are on — `a := point in top`, and for a line, a circle,
    /// an arc, a spline or an ellipse, every point it mints or names (§6.7).  Its span is at
    /// the end of the trailers, so an appended clause lands after `hint`/`class` and never
    /// races `class_span`'s offset.
    pub membership: Membership,
    /// The `( … )` after the name — what the thing is made of — or an empty span at the name's
    /// end when none was written.
    pub list_span: Span,
    /// An explicit closing edge (`-> close`). Its span includes the marker and word.
    pub close: Option<Span>,
    /// Where the `)` goes when a name is minted for this anonymous declaration: a chain link
    /// is named in parentheses, `(l := line(a, b)) -> …`, since `:=` binds looser than `->`.
    /// `None` where `name := ` alone stands at the name's span — a statement's whole value.
    pub mint_close: Option<usize>,
    /// A spline **through** the corners of a named open chain (#243 L7), `spline(through: rims,
    /// start: l, end: m)`: its control points minted, its ends' tangents along `start:` and
    /// `end:` where they are written (`flatten::through`).  `None` for every other declaration.
    pub through: Option<Through>,
    /// A circle's **normal** (#363 S6), `circle(center: o, normal: ax)`: what the circle stands
    /// square to, where its centre stands in space — an axis or a line named, or an axis of its
    /// own seeded along a direction, `normal: hint(dir: (0, 0, 1))` — the plane it is drawn in
    /// minted through the centre (`program::entities::circles_in_space`).  `None` for every
    /// other declaration, and for a circle drawn `in` a plane.
    pub normal: Option<Normal>,
    /// Which way an arc drawn in a plane turns from its start (#363 S4), `arc(center: c, sense:
    /// cw)`: clockwise, so a chain in a plane may turn right at it — drawn counter-clockwise in its
    /// plane turned over (`program::entities::arcs_in_space`).  `None`, counter-clockwise.
    pub sense: Option<Sense>,
    /// Written `frame` (#383): a **spatial frame declared bare**, owning nothing until the
    /// document names what it has — where `plane(…)`, the same kind, is a flat frame over two
    /// axes.  False for every other declaration.
    pub bare: bool,
    /// **A reading at an instant** (#366, #391 S2), `n := x at(under: m) τ`: `x` where the
    /// motion's pose at the roll `τ` carries it — a frame carried, its axes and its origin with
    /// it, a solid placed or a point held, as `x` is.  The flattener writes the statements a
    /// person would (`flatten::carried`) once it knows which; the source keeps the one.  `None`
    /// for every other declaration.
    pub carried: Option<CarriedFrame>,
    /// What a solid is made of, `arm := solid(sec, depth: 4mm) of steel` (#510 P3): a material
    /// of the scope (`syntax::GroupDecl::material`).  `None` for every other declaration, and for
    /// a solid that says nothing of it.
    pub material: Option<Ref>,
    /// **A corner round** (#576): the arc a chain's `A -> round(r: R) B` mints, tangent to both
    /// lines where they were written meeting — oriented, seeded and its branch stated by the
    /// elaborator from that corner (`program::rounds`).  `None` for every other declaration.
    pub round: Option<Box<Round>>,
    /// The children a corner round gave points of their own, where the arc touches this side
    /// (#576): the slot each was written in, now empty, and the corner this side's own text names
    /// there — `None` where the other side names it.
    pub rounded: Vec<(usize, Option<Ref>)>,
}

/// What a corner round rounds (`Decl::round`, #576): the line the walk arrives along, the one
/// it leaves along, and the point the two were written meeting at — the **virtual corner**, kept
/// as construction on both lines — where a side names it.  The arc's own start is on `from` and
/// its end on `to`; which way it turns is the corner's, read where it is drawn.
#[derive(Clone, Debug)]
pub struct Round {
    pub from: Ref,
    pub to: Ref,
    pub corner: Option<Ref>,
}

/// What a reading at an instant reads and by what (`Decl::carried`, #366, #391 S2): the source,
/// the `at` as written, and its arguments as a carried point's are held — `under:` and
/// `seen_from:` the frames, the roll the number; or, drawn in a jointed frame (`x in f`, #391 S3),
/// the word `in` and the one argument `in: f`, the instant the frame's value.
#[derive(Clone, Debug)]
pub struct CarriedFrame {
    pub source: Ref,
    pub word: Name,
    pub args: Vec<OpArg>,
}

/// The label of the frame a reading draws its source in, `x in f` (#391 S3): the `in: f` among a
/// `CarriedFrame`'s arguments and the carried points' it is written out to.  A placed solid's
/// `Sweep::Placed::at` is the word itself, its instant the frame's value.
pub const DRAWN_IN: &str = "in";

/// The label of the line or axis a reading slides its source along, `x at(along: l) d` (#1056):
/// the `along: l` among a `CarriedFrame`'s arguments and the carried points' it is written out
/// to, `d` its number a length.  A placed solid's is `Sweep::Placed::along`.
pub const SLID_ALONG: &str = "along";

/// A slide's length as the roll its motion (`program::motions::slide`) is read at, a degree for
/// each of the drawing's `unit`s: said in units, since the length may be written over an unknown.
pub(crate) fn slide_roll(length: &str, unit: &str) -> String {
    format!("({length})*(1deg/1{unit})")
}

/// The length `slide_roll` wrote as `roll`, `None` where it wrote none: what a printer says.
pub(crate) fn slide_length(roll: &str) -> Option<&str> {
    let (length, unit) = roll.strip_prefix('(')?.strip_suffix(')')?.rsplit_once(")*(1deg/1")?;
    is_name(unit).then_some(length)
}

/// The word a named thing is mirrored by, `b := a mirrored(front)` ([0.238]): a `CarriedFrame`
/// whose one argument is the datum plane named.
pub const MIRRORED: &str = "mirrored";

/// What a spline through a chain's corners names (`Decl::through`): the chain, and the lines (or
/// axes) its tangents at its first and last corner run along, where they are written.
#[derive(Clone, Debug)]
pub struct Through {
    pub chain: Ref,
    pub start: Option<Ref>,
    pub end: Option<Ref>,
}

impl Decl {
    /// Whether it may read a motion — a solid, an envelope, a meshing: seen, where a frame that
    /// moves has it in its block, as that frame sees it (`Membership::stands`).
    pub fn reads_motion(&self) -> bool {
        matches!(self.kind, EntKind::Solid | EntKind::Envelope | EntKind::Meshing)
    }

    /// A point built rather than parsed: seeded at `seed`, or at a place, with no clause in any
    /// text to write a solve back into.
    pub fn point(name: DeclName, seed: [f64; 2], seed_at: Option<AtRef>) -> Decl {
        Decl {
            annotations: Default::default(),
            kind: EntKind::Point,
            name,
            children: Vec::new(),
            seed: seed.to_vec(),
            seed_text: vec![None; 2],
            seed_spans: Vec::new(),
            hint_span: None,
            knots: None,
            weights: None,
            curve: None,
            computed: None,
            class: Default::default(),
            class_span: Span::default(),
            seed_at,
            seed_names: Vec::new(),
            sweep: None,
            seen_from: None,
            angular_span: None,
            membership: Membership::default(),
            list_span: Span::default(),
            close: None,
            mint_close: None,
            through: None,
            normal: None,
            sense: None,
            bare: false,
            carried: None,
            material: None,
            round: None, rounded: Vec::new(),
        }
    }

    /// A line between two points named elsewhere, built rather than parsed: nothing to seed, no
    /// clause to write back into.
    pub fn line(name: DeclName, from: Ref, to: Ref, class: Classes) -> Decl {
        Decl {
            kind: EntKind::Line,
            children: vec![vec![Kid::Ref(from)], vec![Kid::Ref(to)]],
            seed: Vec::new(),
            seed_text: Vec::new(),
            class,
            ..Decl::point(name, [0.0; 2], None)
        }
    }

    /// A frame declared bare, built rather than parsed (`f := frame`, §6.7): no axes until they
    /// are named, and no seed.
    pub fn frame(name: DeclName) -> Decl {
        Decl {
            kind: EntKind::Frame,
            children: vec![Vec::new(); 3],
            seed: vec![0.0; 3],
            seed_text: vec![None; 3],
            bare: true,
            ..Decl::point(name, [0.0; 2], None)
        }
    }

    /// `k := trace(leg.toe over theta in (0, 360))` — the declaration a curve definition makes.
    pub fn curve(name: DeclName, curve: CurveSpec, class: Classes, class_span: Span) -> Decl {
        Decl {
            annotations: Default::default(),
            kind: EntKind::Curve,
            name,
            children: Vec::new(),
            seed: Vec::new(),
            seed_text: Vec::new(),
            seed_spans: Vec::new(),
            hint_span: None,
            knots: None,
            weights: None,
            curve: Some(curve),
            class,
            class_span,
            computed: None,
            seed_at: None,
            seed_names: Vec::new(),
            sweep: None,
            seen_from: None,
            angular_span: None,
            membership: Membership::default(),
            list_span: Span::default(),
            close: None,
            mint_close: None,
            through: None,
            normal: None,
            sense: None,
            bare: false,
            carried: None,
            material: None,
            round: None, rounded: Vec::new(),
        }
    }
}

/// Plane membership and its provenance (§6.7). Written clauses may be edited;
/// inherited membership must retain the block or declaration that supplied it.
#[derive(Clone, Debug, Default)]
pub struct Membership {
    plane: Option<Ref>,
    /// The further planes a point is drawn in (`point in P, G`, §6.7): it is on each, so where
    /// they meet, and drawn in each by a twin of its own (`Sketch::twins`).
    also: Vec<Ref>,
    /// The frames of the further `in` blocks around it (#383), outermost first: it **rides**
    /// on each (its carriers are their joints), and is drawn in the innermost of the path that
    /// has axes — `plane` last.
    rides: Vec<Ref>,
    /// The frames of the `in` blocks around what is read and not drawn — a solid, an envelope, a
    /// meshing (#398 E) — outermost first: no plane of its, but where it stands, so a reading of
    /// a motion there is as the innermost that moves sees it.
    stands: Vec<Ref>,
    /// Where the clause is, or an empty span where one would go — `class_span`'s idiom.
    span: Span,
    from: Source,
}

/// Where a membership came from — see `Membership`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Source {
    /// The statement's own `in PLANE` clause.
    #[default]
    Written,
    /// The `in PLANE { … }` block around it.
    Block,
    /// An enclosing instance's `in PLANE` — the component's statements join the view whole.
    Instance,
}

impl Membership {
    /// The statement's own clause, as parsed.
    pub fn written_at(plane: Ref, span: Span) -> Membership {
        Membership { plane: Some(plane), also: Vec::new(), rides: Vec::new(),
                     stands: Vec::new(), span, from: Source::Written }
    }

    /// The same, on further planes too (`in P, G`).
    pub fn written_on(plane: Ref, also: Vec<Ref>, span: Span) -> Membership {
        Membership { also, ..Membership::written_at(plane, span) }
    }

    /// The further planes, after the first (`in P, G`'s `G`).
    pub fn also(&self) -> &[Ref] {
        &self.also
    }

    /// The same, to rescope.
    pub fn also_mut(&mut self) -> &mut [Ref] {
        &mut self.also
    }

    /// The frames of the blocks around it beyond its own plane (#383), outermost first.
    pub fn rides(&self) -> &[Ref] {
        &self.rides
    }

    /// The same, to rescope.
    pub fn rides_mut(&mut self) -> &mut Vec<Ref> {
        &mut self.rides
    }

    /// The frames of the blocks a reading stands in (#398 E), outermost first.
    pub fn stands(&self) -> &[Ref] {
        &self.stands
    }

    /// The same, to rescope.
    pub fn stands_mut(&mut self) -> &mut Vec<Ref> {
        &mut self.stands
    }

    /// Ride on a frame around everything it is in already: an `in` block outside the one, or
    /// the clause, that gave it its plane (#383).
    pub fn ride_in(&mut self, frame: &Ref) {
        self.rides.insert(0, frame.clone());
    }

    /// Leave the frames `gone` says of: out of the frames it rides on, and out of its plane,
    /// where the innermost frame it still rides on takes the plane's place (none where it rides
    /// on none, and it is then in no frame at all).
    pub fn leave(&mut self, gone: impl Fn(&Ref) -> bool) {
        self.rides.retain(|r| !gone(r));
        if self.plane.as_ref().is_some_and(&gone) {
            self.plane = self.rides.pop();
        }
    }

    /// The same for a reading, which is drawn in none of them and stands in each (`stands`).
    pub fn standing(&self) -> Membership {
        Membership { stands: self.path().cloned().collect(), ..Membership::default() }
    }

    /// Every frame it is in, outermost first: the blocks' and then its plane.
    pub fn path(&self) -> impl Iterator<Item = &Ref> {
        self.rides.iter().chain(self.plane.as_ref())
    }

    /// A membership a *lift* gives a statement it is about to print — written, so it prints,
    /// with no span of its own because there is no source behind it yet.
    pub fn lifted(plane: Ref) -> Membership {
        Membership::written_at(plane, Span::default())
    }

    /// Which plane, however the statement came by it: what resolution and the model ask.
    pub fn plane(&self) -> Option<&Ref> {
        self.plane.as_ref()
    }

    /// The same, to rescope — `flatten::rewrite` makes every reference absolute.
    pub fn plane_mut(&mut self) -> Option<&mut Ref> {
        self.plane.as_mut()
    }

    /// The clause the statement may **spell** — `None` where the plane came from a block or an
    /// enclosing instance, which wrote it once already.
    pub fn written(&self) -> Option<&Ref> {
        (self.from == Source::Written).then_some(self.plane.as_ref()).flatten()
    }

    /// Where the clause is, or would go.
    pub fn span(&self) -> Span {
        self.span
    }

    pub fn set_span(&mut self, span: Span) {
        self.span = span;
    }

    /// Put the statement in a plane it is not already in, saying where the clause came from;
    /// `false` when it is already in one, which is a plane given twice.
    pub fn join(&mut self, plane: &Ref, from: Source) -> bool {
        if self.plane.is_some() {
            return false;
        }
        self.plane = Some(plane.clone());
        self.from = from;
        true
    }

    /// Why a second plane is refused, in the words of whoever gave it the first.
    pub fn cause(&self) -> &'static str {
        match self.from {
            Source::Written => "already in a plane",
            Source::Block => "already in a plane: the block around it says which",
            Source::Instance => "already in a plane: the `in` on the instance says which",
        }
    }

    /// Whether an *edit* may write the clause here — a plane a block or an instance gave the
    /// statement is not this statement's to rewrite.
    pub fn editable(&self) -> bool {
        self.from == Source::Written
    }

    /// Who gave the statement its plane — the flattener asks, since a plane an *instance* gave
    /// was written in the caller's scope and resolves there, not in the component's.
    pub fn source(&self) -> Source {
        self.from
    }
}

/// An `in PLANE { … }` block's own text (§6.7): the header (`in PLANE {`) and the closing
/// brace.  The statements inside are the enclosing body's own — hoisted at parse, each stamped
/// with the plane — so nothing else remembers the block existed, and this is what `edit::remove`
/// splices when the plane goes: the header and the brace come out, and the statements stay.
#[derive(Clone, Debug)]
pub struct InBlock {
    pub plane: Ref,
    pub header: Span,
    pub close: Span,
    /// Whether the header declares the frame, `in (f := frame) { … }` (#383): the declaration
    /// is a statement of its own whose span lies inside the header, so deleting the frame takes
    /// the header whole and the body's statements stay.
    pub declares: bool,
}

/// A declared angular domain; it is data, not a solver unknown or hint.
#[derive(Clone, Debug)]
pub struct AngularSpan {
    pub from: Arg,
    pub to: Arg,
    /// The parameter a reading over an interval of the roll names (#391 S2): `envelope(tool
    /// over t in (a, b))`, `meshing(f1, f2 over t in (a, b))`.  `None` for a surface's span,
    /// which is an angle of a revolution and no reading.
    pub over: Option<RunsOver>,
    /// Which cut a planar envelope takes where its tool cuts twice (`side: near | far` of the
    /// instant centre, §6.15.1); a word, checked where the envelope is built.
    pub side: Option<Name>,
    /// A meshing's first flank eased (§6.15.4, #345): `ease: M, along: l, profile: κₚ,
    /// lengthwise: κₗ`.
    pub ease: Option<Box<EaseSpec>>,
}

impl AngularSpan {
    /// What the number the reading runs over is called (#391 S2): the parameter it names, or the
    /// shared roll's name where it names none (a surface's span).
    pub fn running(&self) -> &str {
        self.over.as_ref().map_or(crate::model::Running::ROLL, |o| o.name.text.as_str())
    }
}

/// **What a reading over an interval names it by** (#391 S2): `over t in (a, b)`, the parameter's
/// name and its interval written in place — the ends the reading's `from`/`to` — or `over t`, a
/// parameter declared where it is read (`param t: Angle over (a, b)`), whose ends the flattener
/// writes in (`declared`).
#[derive(Clone, Debug)]
pub struct RunsOver {
    pub name: Name,
    pub declared: bool,
}

/// **Ease-off** as a meshing's declaration writes it (§6.15.4, #345): the point it is eased
/// about, the line it runs lengthwise along, and the curvatures across and along it.
#[derive(Clone, Debug)]
pub struct EaseSpec {
    pub about: Ref,
    pub along: Ref,
    pub profile: Arg,
    pub lengthwise: Arg,
}

impl EaseSpec {
    pub fn refs_mut(&mut self) -> [&mut Ref; 2] {
        [&mut self.about, &mut self.along]
    }

    pub fn args_mut(&mut self) -> [&mut Arg; 2] {
        [&mut self.profile, &mut self.lengthwise]
    }
}


/// A prism, revolution, or body operation (§6.9). Numeric arguments remain
/// expressions until elaboration.
#[derive(Clone, Debug)]
pub enum Sweep {
    /// A solid placed at one angle of a named rigid motion, or `along` a line or an axis, that
    /// named and `at` a length (#1056).
    Placed { motion: Option<Ref>, at: Arg, along: bool },
    /// A solid's mirror image (#1056, [0.310]), `b := a mirrored(side)`, along the world's axis
    /// `axis` — written by the flattener (`flatten::reflected`), never parsed.
    Mirrored { axis: u8 },
    /// The continuous union of a solid under a finite motion interval: `sweep(tool over t in
    /// (a, b))` (#391 S2).
    Swept { motion: Option<Ref>, from: Arg, to: Arg, over: RunsOver },
    /// The same over the whole roll (#271, #737): `solid({ p | p inside(under: m) tool })`, the
    /// roll found after the solve, as a prism through everything's extent is, through the bodies it
    /// is cut from or kept in common with — none of which it names.
    Rolled { motion: Option<Ref> },
    /// `from: a, to: b` — signed ordinates along the plane's normal; `draft: θ` tapers the sides
    /// from the face's own plane, the parting plane (#245).
    Prism { from: Arg, to: Arg, draft: Option<Arg> },
    /// A positive magnitude, kept until elaboration can validate its evaluated expression.
    Depth { depth: Arg, draft: Option<Arg> },
    /// A prism through everything (#737), `std.solids.Through(F)` read as the sweep it says
    /// (`flatten::said`): it names no body, the evaluator bounding it by every body it is cut from
    /// or kept in common with.  The retired `through:` label is refused for the set it says.
    Through,
    /// `std.solids.Revolution(F, about: ax, from: a, to: b)` — a turn about a line in the face's
    /// own plane over the interval `(a, b)` of the roll, each end as written (`None` where it is
    /// left out: `0deg` and `360deg`).  Which end is nothing, how far and which way are numbers,
    /// decided where the ends are evaluated (`program::solids::build`), never on their text.
    Revolve { axis: Ref, from: Option<Arg>, to: Option<Arg> },
    /// `body := solid(block)` — a stock, or a term: what it is made of is in the list, and the
    /// `union`/`cut`/`common` statements say the rest.
    Body,
    /// `blank := solid(R)`, R a set — the points inside it (§6.21): written as a `Body` over the
    /// set, and made this by the flattener, which applies the set to the hidden `probe` point
    /// (`probe inside R`) and whose bounds the elaborator reads as the solid's terms.
    Region { probe: Ref },
    /// `duct := sweep(Station(guide).f over s)` — **a face family** (#243 L1): the solid a face of
    /// an instance sweeps as one of its numeric formals runs over a declared parameter's interval
    /// (#398 B).  The instance is written in place and drawn once, hidden, at the middle of the
    /// interval; the family solves it again at every station (`solid::family`).
    Family(Box<FamilySpec>),
    /// **The body a file gives** (#993 stage 2): what a given module contributes, named by the
    /// module's path (`bracket`) — made by the flattener where a document reads that name
    /// (`flatten::given`), never parsed.  The file and what the kernel read of it, shared.
    Given(Box<GivenAt>),
}

/// A face of an instance written in place, as one of the instance's numbers runs — what a face
/// family is a family of (#243 L1, §6.5 one dimension up).
#[derive(Clone, Debug)]
pub struct FamilySpec {
    /// The instance, its name a key the source cannot write (`#f0`, the families counted in
    /// the order written): the station.
    pub instance: Instance,
    /// The face's path inside it (`sec.profile`).
    pub face: Ref,
    /// The declared parameter it runs over, `over s` (#398 B): its formal that runs is the one
    /// the call gives it (`s: u` over `u`), or else the one named as it.
    pub swept: Name,
    /// The parameter's interval, empty as parsed; numbers once the flattener has settled them.
    pub domain: (String, String),
    /// The running number's absolute name once the flattener has bound it (`#f12.s`) — `None`
    /// until then, or where it could not.
    pub held: Option<String>,
    /// Over a chain (#243 L4), every leg the flattener drew: its running number and the index of
    /// its link, where the leg's `s` starts — empty for a family over one path.  `held` is then
    /// the first leg's.
    pub legs: Vec<(String, f64)>,
}

impl Sweep {
    /// Every number it was written over, for the flattener to settle a component's parameters
    /// into: an extent is written in the little language a dimension is, and a `param` is in
    /// scope for it.
    pub fn args_mut(&mut self) -> Vec<&mut Arg> {
        match self {
            Sweep::Placed { at, .. } => vec![at],
            Sweep::Swept { from, to, .. } => vec![from,to],
            Sweep::Prism { from, to, draft } => [from, to].into_iter().chain(draft).collect(),
            Sweep::Depth { depth, draft } => std::iter::once(depth).chain(draft).collect(),
            Sweep::Revolve { from, to, .. } => from.iter_mut().chain(to).collect(),
            Sweep::Body | Sweep::Through | Sweep::Region { .. } | Sweep::Mirrored { .. }
                | Sweep::Rolled { .. } | Sweep::Family(_) | Sweep::Given(_) => Vec::new(),
        }
    }

    /// A prism's draft (#245), where one is written.
    pub fn draft(&self) -> Option<&Arg> {
        match self {
            Sweep::Prism { draft, .. } | Sweep::Depth { draft, .. } => draft.as_ref(),
            _ => None,
        }
    }

    /// A prism's draft slot, `None` for a sweep that takes none.
    pub fn draft_mut(&mut self) -> Option<&mut Option<Arg>> {
        match self {
            Sweep::Prism { draft, .. } | Sweep::Depth { draft, .. } => Some(draft),
            _ => None,
        }
    }

    /// The revolution axis, the motion, a region's probe: what it names, for walks that rewrite
    /// references.
    pub fn references_mut(&mut self) -> Vec<&mut Ref> {
        match self {
            Sweep::Placed { motion, .. } | Sweep::Swept { motion, .. } | Sweep::Rolled { motion } =>
                motion.iter_mut().collect(),
            Sweep::Revolve { axis, .. } => vec![axis],
            Sweep::Region { probe } => vec![probe],
            Sweep::Prism { .. } | Sweep::Depth { .. } | Sweep::Body | Sweep::Through
                | Sweep::Mirrored { .. } | Sweep::Family(_) | Sweep::Given(_) => Vec::new(),
        }
    }

    pub fn references(&self) -> Vec<&Ref> {
        match self {
            Sweep::Placed { motion, .. } | Sweep::Swept { motion, .. } | Sweep::Rolled { motion } =>
                motion.iter().collect(),
            Sweep::Revolve { axis, .. } => vec![axis],
            Sweep::Region { probe } => vec![probe],
            Sweep::Prism { .. } | Sweep::Depth { .. } | Sweep::Body | Sweep::Through
                | Sweep::Mirrored { .. } | Sweep::Family(_) | Sweep::Given(_) => Vec::new(),
        }
    }
}

/// A given body where it is read (`flatten::given`): what its file gave, the frame whose axes the
/// file's are there (the world's where none), and the turn of each `ring`'s copy it is in,
/// outermost first — the ring's centre, which copy, and of how many — every name absolute.
#[derive(Clone, Debug)]
pub struct GivenAt {
    pub file: std::sync::Arc<crate::modules::Given>,
    pub frame: Option<Ref>,
    pub turns: Vec<(Ref, u32, u32)>,
}

/// Which way a partial revolution turns.  **A word, never a sign** (§9.2): a negative sweep is
/// refused where it is written, because `sweep(-90deg)` says nothing a reader can picture.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Sense {
    #[default]
    Ccw,
    Cw,
}

/// A named child, an anonymous point seed, or a face written inside a solid. Only chain
/// desugaring may leave a partial child list; threading fills it before elaboration.
///
/// (A circle's `normal:` is no child: `Normal`, beside this.)
/// `D` is a syntax declaration here and an IR declaration after lowering.
#[derive(Clone, Debug)]
pub enum Kid<D = Decl> {
    /// `l := line(a, b)` — the point is named, and named somewhere else.
    Ref(Ref),
    /// `line l(hint((0, 0)), …)` — an anonymous point, and where its solve begins.  The
    /// same clause as everywhere else in the language, one level down.
    Hint(KidSeed),
    /// `block := solid(face(a, b, c, -> close), depth: t)` — a private section.
    Face { decl: Box<D>, span: Span },
    /// `tooth := face(root, flank from p to q, tip)` — the stretch of a curve between two points
    /// held on it (`p coincident flank`), a face's edge (§6.8).  Only a face's loop holds one.
    Trim { curve: Ref, from: Ref, to: Ref, span: Span },
}

impl<D> Kid<D> {
    /// The one reference a slot holds, where it holds exactly one — a name, not a trim.
    pub fn as_ref(&self) -> Option<&Ref> {
        match self {
            Kid::Ref(r) => Some(r),
            Kid::Hint(_) | Kid::Face { .. } | Kid::Trim { .. } => None,
        }
    }
    /// Every reference the slot names: a trim names its curve and both points, and a walk
    /// asking what a statement depends on must see all three.
    pub fn refs(&self) -> Vec<&Ref> {
        match self {
            Kid::Ref(r) => vec![r],
            Kid::Trim { curve, from, to, .. } => vec![curve, from, to],
            Kid::Hint(_) | Kid::Face { .. } => Vec::new(),
        }
    }
    pub fn refs_mut(&mut self) -> Vec<&mut Ref> {
        match self {
            Kid::Ref(r) => vec![r],
            Kid::Trim { curve, from, to, .. } => vec![curve, from, to],
            Kid::Hint(_) | Kid::Face { .. } => Vec::new(),
        }
    }
}

/// **What a circle in space stands square to** (#363 S6), its `normal:`: an axis or a line the
/// document names, or an axis of the circle's own, seeded along a direction as a plane's `u:` is
/// — `normal: hint(dir: (0, 0, 1))`, or `hint(dir: g)` read off geometry — free for its
/// constraints to turn, and written back where a solve turns it.
#[derive(Clone, Debug)]
pub enum Normal {
    Axis(Ref),
    Seed(KidSeed),
}

impl Normal {
    /// What it names: the axis or line, or what its seed's direction is read off.
    pub fn refs_mut(&mut self) -> Vec<&mut Ref> {
        match self {
            Normal::Axis(r) => vec![r],
            Normal::Seed(s) => s.dir.iter_mut().flat_map(|d| d.refs_mut()).collect(),
        }
    }
}

/// The seed inside a child slot: an anonymous point's `x` and `y`, or an axis's direction `x`,
/// `y`, `z` (a plane's `u:` and `v:`), carried exactly as `Decl::seed` / `seed_text` /
/// `seed_spans` carry an entity's own scalars, and for the same reasons — a solve splices the
/// numbers and never the words around them.  An unwritten key is an empty span and reads as 0.
#[derive(Clone, Debug, Default)]
pub struct KidSeed {
    pub v: [f64; 3],
    /// As written, where it was written as an expression over the parameters in scope.
    pub text: [Option<String>; 3],
    /// Where each number sits in the source.
    pub spans: [Span; 3],
    /// The whole `hint(…)`, so a writeback that has to add a key can rewrite it.
    pub span: Span,
    /// The slot is an axis's (a plane's `u:` and `v:`), so the seed is its direction, `dir:`.
    pub axis: bool,
    /// `hint(dir: up)`: the direction given as geometry, in place of the three numbers.
    pub dir: Option<DirRef>,
}

/// `hint(dir: g)`, `hint(dir: up, turn: -90deg, about: g)` — a direction given as geometry: an
/// axis's own, a line's from its `p1` to its `p2`, a plane's normal (`P.n`), read in space where
/// each stands, and turned `turn:` (counter-clockwise looking down it) about a second one.  The
/// place seed (`AtRef`) for directions (§6.4): it reads seeds, never solved values, and a solve
/// writes nothing back over it.
#[derive(Clone, Debug)]
pub struct DirRef {
    pub what: Ref,
    pub about: Option<Ref>,
    pub turn: Option<(String, Span)>,
}

impl DirRef {
    pub fn refs(&self) -> impl Iterator<Item = &Ref> {
        std::iter::once(&self.what).chain(self.about.iter())
    }

    pub fn refs_mut(&mut self) -> impl Iterator<Item = &mut Ref> {
        std::iter::once(&mut self.what).chain(self.about.iter_mut())
    }
}

/// `hint(at: c, bearing: u + phase)` — a place given as geometry: at a point, or at the edge
/// of a circle at a bearing from the page's x-axis; or a step from point `a`:
/// `hint(at: a, toward: b, by: f, turn: θ)` is the fraction `f` (1 if unsaid) of the way to
/// point `b`, turned `θ` about `a`, and `along: l` in place of `toward:` steps by `f` times line
/// `l`'s own run, `p1` to `p2`.  The place keys of the one seed clause (§6.4), read out of it
/// beside the scalars.
/// A place drawn in another view than the seeded point is read where it stands in space and
/// projected into the seeded point's view.
#[derive(Clone, Debug)]
pub struct AtRef {
    pub what: Ref,
    pub bearing: Option<(String, Span)>,
    pub toward: Option<Ref>,
    pub along: Option<Ref>,
    pub by: Option<(String, Span)>,
    pub turn: Option<(String, Span)>,
    /// `hint(at: P, (3, 4))`: the place `(3, 4)` in plane `P`'s own coordinates, read in
    /// space and seen in the seeded point's plane.
    pub x: Option<(String, Span)>,
    pub y: Option<(String, Span)>,
    /// `hint(at: f, (3, 4, 5))`: the third of a place in a spatial frame's coordinates, out
    /// along it (#383).
    pub z: Option<(String, Span)>,
}

impl AtRef {
    /// The place `what` stands, with no step from it.
    pub fn at(what: Ref) -> AtRef {
        AtRef {
            what,
            bearing: None,
            toward: None,
            along: None,
            by: None,
            turn: None,
            x: None,
            y: None,
            z: None,
        }
    }

    /// The texts the place reads numbers from — a bearing, a fraction, a turn, a plane's
    /// coordinates — for the walks that resolve and substitute them.
    pub fn texts_mut(&mut self) -> impl Iterator<Item = &mut (String, Span)> {
        [&mut self.bearing, &mut self.by, &mut self.turn, &mut self.x, &mut self.y, &mut self.z]
            .into_iter()
            .flatten()
    }

    pub fn texts(&self) -> impl Iterator<Item = &(String, Span)> {
        [&self.bearing, &self.by, &self.turn, &self.x, &self.y, &self.z].into_iter().flatten()
    }
}

/// A constraint statement: `p0 distance(80) p1 at (12, -4)`.
#[derive(Clone, Debug)]
pub struct Relation {
    pub form: RelationForm,
    /// Where the callout was dragged to, if anywhere.  A seed: inert, and written back.
    pub place: Option<(f64, f64)>,
    /// Where `at (t, r)` sits in the source, so a callout dragged somewhere else rewrites those
    /// characters instead of the statement around them.  Empty for a relation that was built
    /// rather than parsed, and for one that carries no placement — in both cases there is no
    /// text yet, and the writeback appends after the statement.
    pub place_span: Span,
    /// Written `claim …` (§9.7): stated as expected to add no rank, judged by the diagnosis and
    /// never solved for.
    pub claim: bool,
    /// Written in a `claim { … }` block (§9.7, #460), by the block's id: one of the statements
    /// the claim makes of its witnesses, solved for them after the drawing and judged with the
    /// rest of the block.  Stamped by the parser, which hoists the block's statements and sets
    /// `claim` on each, so nothing that solves the drawing sees it.
    pub witness: Option<StmtId>,
    /// The classes the statement carries (`a distance(80) b class ref`), which is how a
    /// dimension's callout is given a look of its own — or none, under `display: none` — the
    /// way a declaration's is (§13.2).  A relation that states no dimension draws nothing, and a
    /// class on it is inert.
    pub class: Classes,
    /// Where the clause is, or an empty span where one would go.
    pub class_span: Span,
    /// The defined word this relation was written with, where it was (§9.9): the flattener
    /// replaces the statement's form by the word's body and keeps the word here.
    pub word: Option<Worded>,
    /// Set by the flattener on a set's body row stated as its derivative (§6.21).
    pub along: Option<Along>,
    /// Set by the flattener on every relation the body of a set states of the point a use puts on
    /// it (§6.21, #106).
    pub used: Option<Used>,
    /// Set by the flattener on every relation a set's body made (§6.21): a set is points in
    /// space, so the relation is the one in space wherever its operands are drawn
    /// (`program::reading::in_space`).
    pub space: bool,
    /// Written under `every t:` (#74): its bound is a limit all along the stretch.  Set
    /// by the flattener, which walks the block away.
    pub over: Option<Box<Stretch>>,
    /// Written inside `initially { … }` (#339 D2, D3): a row of a body's home alone — a traced
    /// body's or a face family's.  Stamped by the parser, which hoists the block's relations.
    pub initially: bool,
    /// The frames of the `in` blocks written around it, outermost first (#398 B), as a
    /// declaration's membership keeps them: inside a frame with a value, the planes the block
    /// draws in are read where the value puts them, and a relation there reads them so too.
    /// Stamped by the parser, which hoists the block's statements.
    pub within: Vec<Ref>,
    /// A defined word's use, named (`rim := b0.c0 round(r: 3mm) b0.far`): what its body makes
    /// stands under the name, so a face of a solid it makes is read past the body as
    /// `b0.rim.taken.round` (`flatten::keys::labelled`).  Only a word a file defines makes
    /// anything, so a built-in relation named is refused where it is elaborated.
    pub name: Option<Name>,
}

impl Relation {
    /// Whether any operand is written as a rate (#339 D2): `Written::reads_rate`.
    pub fn reads_rate(&self) -> bool {
        self.form.written().is_some_and(|w| w.reads_rate())
    }

    /// A relation built rather than written: its form and nothing else — no placement, class,
    /// claim, word or derivative.
    pub fn of(form: RelationForm) -> Relation {
        Relation {
            form,
            place: None,
            place_span: Span::default(),
            claim: false,
            witness: None,
            class: Classes::default(),
            class_span: Span::default(),
            word: None,
            along: None,
            used: None,
            space: false,
            over: None,
            initially: false,
            within: Vec::new(),
            name: None,
        }
    }
}

/// The use of a set a relation of its body was stated by (`Relation::used`): the relations of one
/// use are the set, at the use's point.
#[derive(Clone, Debug)]
pub struct Used {
    /// The use's own prefix, which its relations and what its body makes share.
    pub key: String,
    /// The set, as the source calls it, and whether that is no name of it (`SetUse::unnamed`).
    pub set: String,
    pub unnamed: bool,
    /// The point put on it.
    pub point: Ref,
    /// What its body states that is no relation, if anything: such a set is not its relations.
    pub beside: bool,
}

/// Parsed operators and generated registry calls are mutually exclusive.
#[derive(Clone, Debug)]
pub enum RelationForm {
    Written(Written),
    /// `bound`: the number is a bound (§9.6), its direction and an interval's high end.
    Canonical { kind: CKind, args: Vec<Option<Arg>>, bound: Option<(Cmp, Option<Arg>)> },
}

impl RelationForm {
    /// The bound its number is, where it is one (§9.6), in either form: an interval's high end
    /// as the text written, or the number lifted.
    pub fn bound(&self) -> Option<(Cmp, Option<Arg>)> {
        match self {
            Self::Written(w) => w.bound().map(|(cmp, hi)| {
                (cmp, hi.map(|(text, span)| Arg::Dim { text: text.clone(), span: *span }))
            }),
            Self::Canonical { bound, .. } => bound.clone(),
        }
    }

    pub fn written(&self) -> Option<&Written> {
        match self {
            Self::Written(w) => Some(w),
            Self::Canonical { .. } => None,
        }
    }

    pub fn written_mut(&mut self) -> Option<&mut Written> {
        match self {
            Self::Written(w) => Some(w),
            Self::Canonical { .. } => None,
        }
    }

    pub fn canonical_args(&self) -> &[Option<Arg>] {
        match self {
            Self::Canonical { args, .. } => args,
            Self::Written(_) => &[],
        }
    }

    pub fn canonical_args_mut(&mut self) -> &mut [Option<Arg>] {
        match self {
            Self::Canonical { args, .. } => args,
            Self::Written(_) => &mut [],
        }
    }
}

/// One argument as written.
#[derive(Clone, Debug)]
pub enum Arg {
    Ref(Ref),
    Num(f64),
    Int(i64),
    Bool(bool),
    /// A bare identifier in a `Str` slot — `at: start` — or a quoted string.
    Word(String),
    /// Everything after the trailing `==`, verbatim, for `expr::parse`.  Not tokenized here: the
    /// dimension sub-language is `expr.rs`'s, and a second tokenizer would be a second copy of
    /// rules like the one that makes `3 1/8` a number and `31/2` a division.
    Dim {
        text: String,
        span: Span,
    },
    /// A named constraint slot. Pins (`t == 0.4`) constrain the solution; values
    /// inside `hint(…)` only seed it. Selectors such as `end: start` use `Named`.  `dim` is what
    /// the text worked out to, held against what the slot takes where that is known
    /// (`constraints::place_dim`); a bare number, and one the program made, is scalar.
    Seed {
        value: f64,
        pinned: bool,
        dim: crate::units::Dim,
        /// Whose a plain number is, where the drawing's files are of more than one unit.
        whose: crate::expr::Whose,
    },
    /// The same, written over the parameters in scope — `u = u0` inside a component.  Worked out
    /// during expansion and a plain `Seed` from then on.
    SeedExpr {
        text: String,
        pinned: bool,
        span: Span,
    },
    /// A pin to a name nothing in scope defines — `t == s` — which makes the slot's unknown a
    /// **shared contact parameter**: every contact pinned to the same name owns the one unknown,
    /// as every dimension reading a free variable shares it (issue #70, part 2).  Made by the
    /// flattener from a `SeedExpr`, `name` absolute (`leg.s` inside an instance); `seed` is the
    /// statement's own `hint(t: …)`, put beside it by `Written::assemble`.  The slot is `m` times
    /// the unknown plus `c`: `t == s + 120` is 1 and 120 (#75).
    Tie {
        name: String,
        seed: Option<f64>,
        m: f64,
        c: f64,
        span: Span,
    },
}

/// `p0`, `c0.r`.  `path` is empty throughout the flat subset and is here from the start so that
/// `t.lead` and `name[k]` are a parser addition rather than a change of shape.
#[derive(Clone, Debug, PartialEq)]
pub struct Ref {
    pub root: Name,
    pub path: Vec<Seg>,
    pub span: Span,
}

impl Ref {
    /// The direction word this reference is, where it is a bare one of `constraints::ALONG` —
    /// `level(v)`'s `v`, which names a direction and no entity.
    pub fn direction_word(&self) -> Option<&str> {
        let w = self.root.text.as_str();
        (self.path.is_empty() && crate::constraints::Toward::of(w).is_some()).then_some(w)
    }

    pub fn new(name: impl Into<String>) -> Ref {
        Ref { root: Name::new(name), path: Vec::new(), span: Span::default() }
    }

    pub fn field(name: impl Into<String>, f: &str) -> Ref {
        Ref { root: Name::new(name), path: vec![Seg::Field(Name::new(f))], span: Span::default() }
    }

    /// A dotted name (`pad.plate.near`) as a reference, each part at `span`.
    pub fn dotted(text: &str, span: Span) -> Ref {
        let mut parts = text.split('.');
        let root = Name { text: parts.next().unwrap_or_default().to_string(), span };
        let path = parts.map(|f| Seg::Field(Name { text: f.to_string(), span })).collect();
        Ref { root, path, span }
    }

    /// `dotted` of a name that may hold indices, `plate.hole[i + 1].side`: each what a reference's
    /// own is, text the flattener works out.
    pub fn indexed(text: &str, span: Span) -> Ref {
        let Some(at) = text.find('[') else { return Ref::dotted(text, span) };
        let mut r = Ref::dotted(&text[..at], span);
        let mut rest = &text[at..];
        while let Some(inside) = rest.strip_prefix('[') {
            let mut deep = 1;
            let close = inside.find(|c| {
                deep += (c == '[') as i32 - (c == ']') as i32;
                deep == 0
            }).unwrap_or(inside.len());
            r.path.push(Seg::Index(inside[..close].to_string()));
            rest = inside.get(close + 1..).unwrap_or("");
            let to = rest.find('[').unwrap_or(rest.len());
            r.path.extend(rest[..to].split('.').filter(|f| !f.is_empty())
                .map(|f| Seg::Field(Name { text: f.to_string(), span })));
            rest = &rest[to..];
        }
        r
    }

    /// What the reference names, turned round (#1897): `-std.x` of `std.x`, and `std.x` of that.
    pub fn opposite(mut self) -> Ref {
        match self.is_opposite() {
            true => drop(self.path.pop()),
            false => self.path.push(Seg::Opposite),
        }
        self
    }

    /// Whether the reference is written with a sign: an axis or a line turned round (#1897).
    pub fn is_opposite(&self) -> bool {
        self.path.last().is_some_and(Seg::is_opposite)
    }

    /// The member the reference ends in, where the flattener read one (`S.ends`, #188).
    pub fn member(&self) -> Option<Member> {
        match self.path.last() {
            Some(Seg::Member(m)) => Some(*m),
            _ => None,
        }
    }

    /// What the reference is the surface of, where it ends in `.surface` — read or as written
    /// (#783: `S.surface` is `boundary(S)`).
    pub fn surface_of(&self) -> Option<Ref> {
        let (last, rest) = self.path.split_last()?;
        let member = match last {
            Seg::Field(f) => Member::of(&f.text),
            Seg::Member(m) => Some(*m),
            _ => None,
        };
        (member == Some(Member::Surface)).then(|| Ref { path: rest.to_vec(), ..self.clone() })
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum Seg {
    Field(Name),
    /// `p[i + 1]` — *which copy* of a repeated statement, as written.  Held as text because the
    /// index is an expression over the counts and binders in scope, and those are not known until
    /// the block is expanded; `flatten` works it out there.  Spec §12.5.
    Index(String),
    /// The members of a set of faces (#993), as the flattener read them past their solid: what the
    /// set is called, and each face's path.  Never written by the parser.
    Faces(String, Vec<Vec<String>>),
    /// A member no declaration makes, as the flattener read it (#188): never written by the
    /// parser, which reads every field as a `Field`.
    Member(Member),
    /// **The opposite of an axis or a line** (#1897): `-std.x`, the same line turned round,
    /// written before the reference and held after it, so that a name it is given (`aft :=
    /// -std.x`) and a sign before that name compose as any path does.  Two are none, which
    /// `Ref::opposite` sees to.
    Opposite,
}

/// `Seg::Opposite` once resolved, where only text carries a name: a segment the source cannot
/// write.
pub(crate) use crate::vocab::OPPOSITE;

impl Seg {
    /// Whether the step turns what is before it round: as the parser reads it, or as a name's text
    /// carries it.
    pub fn is_opposite(&self) -> bool {
        match self {
            Seg::Opposite => true,
            Seg::Field(f) => f.text == OPPOSITE,
            _ => false,
        }
    }
}

/// **A member every set or solid has and no declaration makes** (Solvent §6.21, #188): where the
/// edge a set is ends (`S.ends`), the whole surface a face or a set lies on (`F.surface`), the
/// solid a face path is of (`A.body`).  Written as a last field, and read so by the flattener
/// only where the name before it is a set or a solid and the field is no name declared there —
/// a member the document declares under one of these words is read as itself — so that nothing
/// downstream matches the word: it matches this.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Member {
    Ends,
    Surface,
    Body,
    /// `F.smooth` past a face (#183, [0.149]): its surface carried on across every seam where a
    /// face of the body goes on from it tangent.
    Smooth,
    /// `S.reach` past an edge a set is (#1931): how far its two faces reach beside it.
    Reach,
}

impl Member {
    /// The word it is written as.
    pub fn word(self) -> &'static str {
        match self {
            Member::Ends => "ends",
            Member::Surface => "surface",
            Member::Body => "body",
            Member::Smooth => "smooth",
            Member::Reach => "reach",
        }
    }

    /// The member a last field is, where it is one (`surface`); whether it is read so is the
    /// flattener's, by what the name before it is.
    pub fn of(word: &str) -> Option<Member> {
        [Member::Ends, Member::Surface, Member::Body, Member::Smooth, Member::Reach].into_iter().find(|m| m.word() == word)
    }

    /// Whether it is a member of an edge, a set on two faces, and not of a face or a solid.
    pub fn of_edge(self) -> bool { matches!(self, Member::Ends | Member::Reach) }

    /// Its spelling once resolved, where only text carries a name (a measurement's argument,
    /// `pad.plate.near.#surface`): a segment the source cannot write.
    pub fn key(self) -> String { format!("#{}", self.word()) }
}

/// `branch(KEY, ±1)` — a recorded root choice under a key `decompose::branch_key_points` could
/// not read as a triple of points.
#[derive(Clone, Debug)]
pub struct Branch {
    pub key: String,
    pub value: i32,
}

impl CurveSpec {
    /// Whether the ends of the interval `name` runs over are what it is, `dim`: a bare number, or
    /// one of its own kind; and the interval, each end that kind of number, where they are worked
    /// out.
    pub fn runs(&self, name: &Name, dim: crate::units::Dim) -> Result<Option<(f64, f64)>, String> {
        let at = 2 * usize::from(self.swept.text != name.text);
        let ends = self.ends.iter().skip(at).take(2)
            .map(|e| e.clone().taken(dim, &name.text).map(|a| a.c))
            .collect::<Result<Vec<_>, _>>()?;
        Ok(match ends[..] {
            [a, b] => Some((a, b)),
            _ => None,
        })
    }
}

impl Arg {
    /// A seed or a pin that is a number and no more: bare, or worked out by the program itself.
    pub fn seed(value: f64, pinned: bool) -> Arg {
        Arg::Seed { value, pinned, dim: crate::units::Dim::SCALAR, whose: None }
    }
}

/// Preserve a seed as a literal or expression, with its span and pin status.
fn seed_arg(value: Option<f64>, text: String, span: Span, pinned: bool) -> Arg {
    match value {
        Some(value) => Arg::seed(value, pinned),
        None => Arg::SeedExpr { text, pinned, span },
    }
}
