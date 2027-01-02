//! **Sets** (§6.21): a shape written as the points that satisfy a predicate, `{ p | p
//! distance(r) c }`, and a family of them as a component whose body is one,
//! `component Sphere(center: point, r: Length) := { p | … }`.
//!
//! Making a set makes nothing: the walk records where it stands (`Site`) and moves on.  What a
//! set means is said where it is used, and a use is applied here — by the routine a relation word
//! is (`flatten::apply`, #103), the set's point its one bound variable — once every name is known
//! (a body is a set of statements, P2, so a use may stand before the set it names):
//!
//! * `q coincident S` is the body with `q` for the bound point — walked like an instance's,
//!   under a prefix of the use's own, so what the body makes privately is made once per use;
//! * `l tangent S` is a contact point declared under that prefix, on `l`, in `S` — the body at
//!   the contact — and the body walked a second time, each relation stated as its
//!   **derivative** at the contact along `l` (`Scope::twin`, `syntax::Along`): `l`'s direction
//!   is in the set's tangent space there.  What the body made of its own moves with the contact
//!   by a tangent unknown of its own (`model::Dual`), solved with the rest;
//! * `S1 tangent(at: m) S2` is each body walked for what it makes and then as its derivative
//!   along two directions solved for at `m`, shared by both: their tangent spaces there are one.
//!
//! Every relation a use makes reads as the statement wrote it (`Relation::word`, the set by
//! name), so a culprit is `l tangent shaft` and not the distance inside the cylinder.

use super::*;
use crate::program::public_path;
use super::apply::{local, Application, Pass, Use};
use crate::lowering::{self, Lowered, Radius, Shape};
use crate::model::TermNumber;
use crate::solid::region::offsets::{self, Bulk};
use crate::constraints::Fixity::{Infix, Prefix};
use crate::syntax::{
    Along, AlongBy, Chained, Cmp, DeclName, Member, Relation, RelationForm, SetLit, Worded, Written,
};

/// Where a set stands: its literal, the scope its body reads names in (an instance's, with its
/// formals bound, for a family's), which definitions it was made in, and what its body is (`shape`).
/// A use's expansion stands where the use does, at the use's path.
#[derive(Clone)]
pub(super) struct Site {
    lit: SetLit,
    scope: Scope,
    /// The use it was made in and the definitions within that, where there are any
    /// (`SetState::within`).
    within: Option<usize>,
    /// Whether it was made in expanding a use of another set.
    in_a_use: bool,
    shape: BodyShape,
    /// The name the document defines it by, where a statement writes it (`ball := { p | … }`).
    written: Option<String>,
    /// Where the document makes it: the set written out, or the call of a family.
    at: Span,
    /// The call of a family that makes it, and the scope that stands in.
    call: Option<std::rc::Rc<(crate::syntax::Instance, Scope)>>,
    /// Whether a round has asked what each thing its body puts its point in is (`memberships`).
    told: bool,
}

/// What a set's body is, read once where the set is made (`Site::of`): every question a use asks
/// of the body, so none scans it again.
#[derive(Clone, Debug, Default)]
struct BodyShape {
    /// A **region** (§6.21, §9.6): its body bounds a number, or says its point is inside or
    /// outside something — so it has no surface to touch.
    region: bool,
    /// The statements that are relations or bounds on measurements, by index: what the body says
    /// of its point.
    relations: Vec<usize>,
    /// The statements stating a number of the set's own, by index: a dimension or a bound on
    /// measurements, but not a bounded side of another set (`region_body`).
    numbers: Vec<usize>,
    /// The statements using another set (`may_use`), by index.
    uses: Vec<usize>,
    /// Whether a block of the body (`repeat a in kept { p in a.side }`) bounds a number or says its
    /// point is inside or outside something: conditions of the set beside its own statements'.
    blocks: bool,
    /// Whether the body says which way its point turns about two others (`ccw`): a condition
    /// of its own beside whatever number it states (#109).
    turns: bool,
    /// What the body makes of its own, which a tangency at a point cannot place (`makes_points`).
    makes: Option<String>,
    /// The set as written, where its point is on a station drawn beside it, left to the solve
    /// (`Site::beside`): a derivative along the set would move that station, which the body does
    /// not make, so nothing is tangent to it yet.
    beside: Option<String>,
    /// A set of one side of another, `{ q | q outside S }` (its body one bounded use of `S`, no
    /// number of its own): `S` as written, and whether it is the outside.
    side_of: Option<(Ref, bool)>,
}

impl BodyShape {
    fn of(lit: &SetLit) -> BodyShape {
        let body = &lit.body;
        let measured = |st: &Stmt| matches!(st.kind, StmtKind::Measured(_));
        let indices =
            |f: &dyn Fn(&Stmt) -> bool| (0..body.len()).filter(|&i| f(&body[i])).collect();
        // a side of another set, grown or not (a bounded distance from it), is a use of it, not a
        // number of this one's; a distance from one is (`std.sets.Offset`'s body)
        let side_of_another = |w: &Written| reaches(w) && w.bound().is_some();
        BodyShape {
            region: body.iter().any(bounds),
            blocks: body.iter().any(|st| matches!(st.kind, StmtKind::Block(_)) && bounds(st)),
            relations: indices(&|st| matches!(st.kind, StmtKind::Relation(_)) || measured(st)),
            // a bound on measurements is a number of this one's, a bound already (#183 F3)
            numbers: indices(&|st| measured(st)
                || written_of(st).is_some_and(|w| w.dim().is_some() && !side_of_another(w))),
            uses: indices(&|st| written_of(st).is_some_and(may_use)),
            turns: body.iter().filter_map(written_of)
                .any(|w| w.word.text == "ccw"),
            makes: makes_points(lit),
            beside: None,
            side_of: side_of(lit),
        }
    }
}

/// Whether a statement of a set's body bounds a number, or says its point is inside or outside
/// something: itself, or, a block, by one it repeats.
fn bounds(st: &Stmt) -> bool {
    match &st.kind {
        StmtKind::Block(b) => b.stmts().any(bounds),
        StmtKind::Measured(_) => true,
        _ => written_of(st).is_some_and(|w| w.states_bound()),
    }
}

/// Whether a statement of a set's body relates anything: itself, or, a block, by one it repeats.
fn relates(st: &Stmt) -> bool {
    match &st.kind {
        StmtKind::Block(b) => b.stmts().any(relates),
        _ => matches!(st.kind, StmtKind::Relation(_) | StmtKind::Measured(_)),
    }
}

/// Whether what a path reads past a set is its surface (`S.surface`).
fn names_surface(rest: &[String]) -> bool {
    matches!(rest, [m] if Member::of(m) == Some(Member::Surface))
}

impl Site {
    /// Its literal, as a use reads it.
    pub(super) fn lit(&self) -> &SetLit {
        &self.lit
    }

    /// See the field.
    pub(super) fn written(&self) -> Option<&str> {
        self.written.as_deref()
    }

    /// See the field.
    pub(super) fn at(&self) -> Span {
        self.at
    }

    /// See the field.
    pub(super) fn in_a_use(&self) -> bool {
        self.in_a_use
    }

    /// The scope its body reads names in.
    pub(super) fn scope(&self) -> &Scope {
        &self.scope
    }

    /// The line whose piece the set is, and the points it is between, where it is one:
    /// `std.sets.Segment`'s body, whose line is drawn beside it.  Whether those are the line's own
    /// ends is its reader's to ask, who knows what each names.
    pub(super) fn segment(&self, units: crate::units::Units) -> Option<[&Ref; 3]> {
        let says: Vec<&Written> = self.lit.body.iter().map(written_of).collect::<Option<_>>()?;
        let bound = self.lit.bound.text.as_str();
        let line = says.iter().find(|w| w.contact() && w.ops.len() == 2
            && ref_text(&w.ops[0]) == bound && w.bound().is_none()).map(|w| &w.ops[1])?;
        // a bound of the point from an end, along the line, at nothing
        let from = |cmp: Cmp| says.iter().find(|w| {
            w.word.text == "distance" && w.ops.len() == 2 && ref_text(&w.ops[1]) == bound
                && matches!(w.bound(), Some((c, None)) if c == cmp)
                && w.args.iter().any(|a| matches!(a, crate::syntax::OpArg::Named(n,
                    crate::syntax::Arg::Ref(r)) if n.text == "along" && ref_text(r) == ref_text(line)))
                && w.dim().is_some_and(|(n, _)| crate::program::written_zero(n, units))
        }).map(|w| &w.ops[0]);
        let ends = [from(Cmp::Ge)?, from(Cmp::Le)?];
        (says.len() == 3).then_some([line, ends[0], ends[1]])
    }

    /// The call of a family that makes it, and the scope that stands in.
    pub(super) fn call(&self) -> Option<&(crate::syntax::Instance, Scope)> {
        self.call.as_deref()
    }

    /// A set made other than by a statement the walk met: a face of a solid (`faces`).
    pub(super) fn new(lit: SetLit, scope: Scope) -> Site {
        Site::of(lowered(lit), scope, None)
    }

    /// This set, written `spelled`, its point also placing a station drawn beside it (`faces`,
    /// #243).
    pub(super) fn beside(mut self, spelled: &str) -> Site {
        self.shape.beside = Some(spelled.to_string());
        self
    }

    /// This set but for the statements `not` picks by index, or `None` where nothing left bounds
    /// its point.
    pub(super) fn without(&self, not: impl Fn(usize) -> bool) -> Option<Site> {
        let mut lit = self.lit.clone();
        lit.body = lit.body.into_iter().enumerate().filter(|(k, _)| !not(*k)).map(|(_, st)| st).collect();
        let left = Site { written: self.written.clone(), ..Site::of(lit, self.scope.clone(), self.within) };
        left.shape.region.then_some(left)
    }

    /// A set whose body is already as a site holds it, its shape read.
    fn of(lit: SetLit, scope: Scope, within: Option<usize>) -> Site {
        let shape = BodyShape::of(&lit);
        let at = lit.span;
        Site { lit, scope, within, in_a_use: false, shape, written: None, at, call: None, told: false }
    }
}

/// A set's body with its sides said as bounds (`Written::lower_side`, #192): the one form a body
/// is turned round, made a surface and held in (`region_body`, `surface_of`, `Walk::apply`).
fn lowered(mut lit: SetLit) -> SetLit {
    for st in lit.body.iter_mut() {
        if let StmtKind::Relation(r) = &mut st.kind {
            if let Some(w) = r.form.written_mut() {
                w.lower_side();
            }
        }
    }
    lit
}

/// Where the walk made a set: the statement that made it — the set written in place, or an
/// instance of a family — at its path, and the scope that statement stands in.
pub(super) struct Made<'m> {
    pub st: &'m Stmt,
    pub path: &'m [PathStep],
    pub outer: &'m Scope,
}

/// One use of a set (§6.21), as `expand_set_uses` found it: the statement as written (`Use`), its
/// relation, the operands naming sets — each by its place and the set by absolute name — and
/// how every relation the use makes reads (`Relation::word`), its parentheses left to each case.
pub(super) struct SetUse<'u> {
    pub(super) u: Use<'u>,
    pub(super) w: &'u Written,
    found: Vec<(usize, String)>,
    worded: Worded,
}

impl SetUse<'_> {
    /// The one set a use of one uses: its operand, and the set by absolute name.
    pub(super) fn set(&self) -> (usize, &str) {
        let (k, abs) = &self.found[0];
        (*k, abs)
    }

    /// Why the use, a claim or stated in a body walked for its derivative, cannot place the
    /// point it reads its sets' bodies at — a point the solve finds, which a claim cannot add and
    /// a derivative cannot move — each said its own way; `None` where it can.  A contact is
    /// refused only where the use was set aside from such a body (`Relation::along`).
    fn refuse_derivative(&self, placed: &Placed) -> Option<String> {
        let rel = self.u.rel;
        let derived = rel.along.is_some() || self.u.scope.twin().is_some();
        Some(match *placed {
            Placed::Contact { name, .. } if rel.claim => format!(
                "a tangency to a set is stated, not claimed: the contact on it is found by the \
                 solve (`l tangent {name}`)"
            ),
            Placed::Contact { word, name } if rel.along.is_some() => format!(
                "a set's body may put its point on another set, not a line tangent to one \
                 (`{word} {name}`)"
            ),
            Placed::Pair(spelled) if rel.claim => {
                format!("a tangency between two sets is stated, not claimed: {spelled}")
            }
            Placed::Pair(spelled) if derived => {
                format!("a set's body may put its point on another set, not state {spelled}")
            }
            Placed::Touch { spelled, .. } if rel.claim || derived => format!(
                "a plane's tangency to a set is stated, and never inside a set's body: {spelled}"
            ),
            Placed::Foot(set) if rel.claim => format!(
                "a point's distance from `{set}` is found by its foot on it, which a claim \
                 cannot add"
            ),
            Placed::Foot(set) if derived => format!(
                "a point's distance from `{set}` has a foot on it, which a derivative cannot \
                 move"
            ),
            _ => return None,
        })
    }
}

/// A definition a set is made through: a component, a family of sets one, or a relation word.
#[derive(Clone, Copy, PartialEq)]
enum Definition {
    Component(usize),
    Word(usize),
}

/// **Where the walk made a set** (#1971): each use of a set expands its body, and a set made in
/// that by a family's call, or in an instance or a word there, is within the definitions it came
/// through and those the set used was within.  One of them met again is a definition over itself,
/// which may have no end, and is counted; definitions each over the next are as many as are
/// written, and end.
pub(super) struct Within {
    /// What the set whose body was being expanded was within.
    of: Option<usize>,
    through: Vec<Definition>,
    /// How many times a definition was met again, this far in.
    again: usize,
    /// The call, or the set written out.
    at: Span,
}

/// The point a set's use reads the set's body at, for the refusals the uses share
/// (`Walk::refused`): each says what the use is, as the statement spells it.
enum Placed<'s> {
    /// `l tangent S`'s contact: the word and the set's name.
    Contact { word: &'s str, name: &'s str },
    /// `S1 tangent(at: m) S2`'s point, the statement spelled.
    Pair(&'s str),
    /// `P tangent(at: m) S`'s point, the statement spelled, and `S` as written.
    Touch { spelled: &'s str, set: &'s str },
    /// `p distance(d, side: outside) S`'s foot, `S` as written.
    Foot(&'s str),
}

impl Placed<'_> {
    /// Why a set's body making `what` of its own, `name` as the statement names the set, cannot
    /// be read at the point — which only the point on it would place; `None` for a contact, what
    /// the body makes moving with it by a tangent unknown of its own (`model::Dual`).
    fn made(&self, name: &str, what: &str) -> Option<String> {
        Some(match *self {
            Placed::Contact { .. } => return None,
            Placed::Pair(spelled) => format!(
                "{spelled} reads each set's body at the point, where `{name}`'s makes `{what}` of \
                 its own, which only the point on it would place"
            ),
            Placed::Touch { spelled, set } => format!(
                "{spelled} reads the set's body at the point, where `{set}`'s makes `{what}` of \
                 its own, which only the point on it would place"
            ),
            Placed::Foot(set) => format!(
                "a point's distance from `{set}` reads its body at the foot, where it makes \
                 `{what}` of its own"
            ),
        })
    }
}

/// A reach read off its set (`Walk::expand_reach`), for the way it is applied: the body measured
/// from — the set's, or its one bound's surface — and the statement in it holding the number
/// its surface is at, the bound on the signed distance toward the outside (`None` an equation),
/// the distance as written and as read, whether the offset grows the set, the scope the set
/// stands in, how the use reads and the set as written.
struct Reached {
    lit: SetLit,
    i: usize,
    cmp: Option<Cmp>,
    text: String,
    d: Aff,
    /// See `Reach::through`, each read as `d` is.
    through: Vec<Aff>,
    grows: bool,
    closure: Scope,
    /// See `Site::within`.
    within: Option<usize>,
    worded: Worded,
    set: String,
}

impl SetState<'_> {
    /// The point `made`, read with the solid's point `of`, or in its place, is read for a solid as
    /// that one is.
    fn read_as(&mut self, of: &str, made: &str) {
        for points in [&mut self.of_solids, &mut self.measured] {
            if points.contains(of) {
                points.insert(made.to_string());
            }
        }
    }

    /// The solid `by`, or a point of it, is made with the set `set`: every instance making the set
    /// and not `by`, however deep each stands, is noted by what its names start with
    /// (`SourceMap::made_of`).  An instance that is itself a set is one.
    pub(super) fn made_with(&mut self, set: &str, by: &str) {
        let own = format!("{set}.");
        // (those the two share stand first, and are long where sets are deep: #1951)
        let same = |a: &str, b: &str| a.bytes().zip(b.bytes()).take_while(|(a, b)| a == b).count();
        let shared = same(&own, by);
        // (and those the last one noted are: a chain's sets stand each in the last, #1971)
        let (last, from) = &self.noted;
        let noted = if *from <= shared { same(&own, last) } else { 0 };
        for (k, _) in own.match_indices('.').skip_while(|(k, _)| *k < shared.max(noted)) {
            let instance = &own[..=k];
            if !self.made_of.contains(instance) {
                self.made_of.insert(instance.to_string());
            }
        }
        self.noted = (own, shared);
    }
}

impl<'a> Walk<'a> {
    /// A set's body, applied for its use `u`: what that makes is within what the set is
    /// (`Within`).  Every use is expanded from the walk's own loop (`expand_set_uses`), so each
    /// body begins a walk, however long the chain of sets it is in.
    fn apply_set(&mut self, u: &Use, within: Option<usize>, app: Application, body: Vec<Stmt>,
                 walks: &[Pass], worded: Worded) {
        let using = std::mem::replace(&mut self.sets.using, within);
        self.apply(u, app, body, &BTreeMap::new(), walks, worded, 0);
        self.sets.using = using;
    }

    /// Where the set `made` makes is made (`Within`), the component or the words being walked with
    /// those its use is in: `None` for one in no definition.
    fn made_within(&mut self, made: &Made) -> Option<usize> {
        let of = self.sets.using;
        let number = |c: &Component| self.prog.components.iter().position(|k| std::ptr::eq(k, c));
        let through: Vec<Definition> = self.instantiating.iter().filter_map(|(c, _)| number(c))
            .map(Definition::Component)
            .chain(self.words.applying.iter().map(|(k, _)| Definition::Word(*k))).collect();
        if through.is_empty() {
            return of;
        }
        let mut around = std::iter::successors(of, |&k| self.sets.within[k].of);
        let met = around.any(|k| self.sets.within[k].through.iter().any(|d| through.contains(d)));
        let again = of.map_or(0, |k| self.sets.within[k].again) + usize::from(met);
        let at = match &made.st.kind {
            StmtKind::Instance(call) => call.component.span,
            _ => made.st.span,
        };
        self.sets.within.push(Within { of, through, again, at });
        Some(self.sets.within.len() - 1)
    }

    /// Whether the set `abs` is within a definition over itself deeper than is read
    /// (`without_end`).
    fn ends_nowhere(&mut self, abs: &str) -> bool {
        let site = &self.sets.made[abs];
        let (within, at) = (site.within, site.lit.body.first().map_or(site.at, |st| st.span));
        self.without_end(within, at)
    }

    /// Whether what is `within` came through one definition more than `MAX_DEPTH` times, each
    /// within the last: said once, at `at` or at the nearest call around it that is the
    /// document's.  Nothing it makes is made.
    fn without_end(&mut self, within: Option<usize>, at: Span) -> bool {
        let Some(k) = within.filter(|&k| self.sets.within[k].again > MAX_DEPTH) else { return false };
        let mut around = std::iter::successors(Some(k), |&k| self.sets.within[k].of)
            .map(|k| self.sets.within[k].at);
        let at = std::iter::once(at).chain(&mut around).find(|&at| self.prog.owns(at)).unwrap_or(at);
        self.once(Code::E103, at, format!("nested more than {MAX_DEPTH} deep: this is defined over \
            itself, and nothing ends it by then"));
        self.sets.cut = true;
        true
    }

    /// A set, made where the walk met it (§6.21) — and where its body is an element's, the
    /// element (`lowering`).
    pub(super) fn set_made(
        &mut self,
        abs: String,
        lit: &SetLit,
        scope: &Scope,
        made: Made,
    ) {
        // (what is asked of a face and stated of a point is said of the text, `lying_points`)
        let mut read = lit.clone();
        read.body.retain(|st| lit.lies(st).is_none());
        let mut site = Site::new(read, scope.clone());
        site.within = self.made_within(&made);
        site.in_a_use = self.sets.applying;
        if let StmtKind::Set(set) = &made.st.kind {
            site.written = Some(set.name.text.clone());
        }
        if let StmtKind::Instance(call) = &made.st.kind {
            site.at = call.component.span;
            site.call = Some(std::rc::Rc::new((call.clone(), made.outer.clone())));
        }
        self.sets.made.insert(abs.clone(), site);
        if !abs.contains('#') {
            self.sets.by.insert(public_path(&abs), made.st.id);
        }
        // a set made inside a predicate's use is made once per use, and is that use's: no
        // drawing of its own
        let applied = self.sets.applying || !self.words.applying.is_empty();
        if self.sym.is_some() || applied || !matches!(scope.pred.pass, Pass::Itself)
            || self.sets.unlowered.contains(&abs)
        {
            return;
        }
        let Some(shape) = lowering::shape(lit) else { return };
        let form = shape.form();
        let drawn = match shape {
            Shape::Circle { centre, radius, .. } => {
                self.lower_circle(&abs, centre, radius, scope, made)
            }
        };
        if drawn {
            self.sets.lowered.insert(abs, form);
        }
    }

    /// **A set whose body is a circle's is the circle** (#105, §6.21): `{ p | p coincident P; p
    /// distance(r) o }` is drawn as `circle(center: o)` with `radius(r)` on it, so it solves,
    /// drags and is dimensioned as one, and a point is put on it as on any circle.  The circle is
    /// what the set's statement made, under the set's name; its radius is the body's distance,
    /// drawn where the body writes it — or, for a family's instance, where the call gives it.
    /// Whether `P` is a plane and `o` a point drawn in it is the elaborator's question
    /// (`lowering::refused`): where either is not, the set is walked again as a set.  Whether
    /// it drew one.
    fn lower_circle(&mut self, abs: &str, centre: &Ref, radius: Radius, sc: &Scope, made: Made)
        -> bool {
        let Made { st, path, outer } = made;
        // what the source calls it, and for a family's instance the call its number is given in
        let (written, call) = match &st.kind {
            StmtKind::Set(set) => (&set.name, None),
            StmtKind::Instance(inst) => (&inst.name, Some(inst)),
            _ => return false,
        };
        let seed = value_aff(radius.text, &*sc.vals, self.units).ok().and_then(|a| a.stated())
            .filter(|r| r.is_finite() && *r > 0.0);
        // a set written in place, or an unnamed call, is named nothing the source can say
        let name = if outer.stamps.anonymous || written.text.starts_with('#') {
            let at = written.span.lo as usize;
            DeclName::Key(Name { text: abs.to_string(), span: Span::at(at) })
        } else {
            DeclName::Written(written.clone()).prefixed(abs.to_string(), outer.block.copies)
        };
        let mut d = Decl::point(name, [0.0; 2], None);
        d.kind = crate::model::EntKind::Circle;
        d.children = vec![vec![Kid::Ref(centre.clone())]];
        d.seed = vec![seed.unwrap_or(1.0)];
        d.seed_text = vec![None];
        self.names.insert(abs.to_string());
        let decl = Stmt { id: st.id, kind: StmtKind::Decl(d), span: st.span, chained: Chained::No };
        self.out.push((decl, path.to_vec(), sc.clone()));
        // drawn and edited where the number is written; a call that gives none draws what it
        // comes to
        let span = radius.at(call).unwrap_or(Span::at(st.span.lo as usize));
        let word = radius.word.span;
        let dim = crate::syntax::OpArg::Dim(radius.text.to_string(), span);
        let stated = relation(("radius", word), Prefix, vec![local(abs, word)], vec![dim], st.span);
        if let Some(r) = self.settle_relation(&stated, &sc.vals, sc) {
            // the circle by its absolute name, which the body's scope may be closed to
            let named = Scope { prefixes: vec![String::new()], closed: false, ..sc.clone() };
            let kind = StmtKind::Relation(r);
            let rel = Stmt { id: st.id, kind, span: st.span, chained: Chained::No };
            self.out.push((rel, path.to_vec(), named));
        }
        true
    }

    /// Every set drawn as an element, what its shape names resolved where its body reads it —
    /// for the elaborator to judge (`lowering::refused`).
    pub(super) fn to_judge(&self, alias: &BTreeMap<String, String>) -> Vec<Lowered> {
        self.sets.lowered.iter().map(|(key, form)| {
            let site = &self.sets.made[key];
            let mut form = form.clone();
            for r in form.refs() {
                *r = r.take().and_then(|r| self.absolute(&r, &site.scope, alias));
            }
            Lowered { key: key.clone(), form }
        }).collect()
    }

    /// A reference read where `sc` reads it, made absolute — `None` where it names a set or
    /// nothing.
    pub(super) fn absolute(&self, r: &Ref, sc: &Scope, alias: &BTreeMap<String, String>) -> Option<Ref> {
        let (abs, rest) = self.look(alias).find(r, sc)?;
        if rest.is_empty() && self.sets.made.contains_key(&abs) {
            return None;
        }
        let path = rest.into_iter().map(|f| Seg::Field(Name::new(f))).collect();
        Some(Ref { root: Name { text: abs, span: r.span }, path, span: r.span })
    }

    /// A statement's use of a set: the relation, which operand names the set and the sets its
    /// operands name, by absolute name — `None` for a statement naming none.  Only `coincident`
    /// and `tangent` between two operands may use one.
    fn set_use<'s>(
        &mut self,
        st: &'s Stmt,
        sc: &Scope,
        alias: &BTreeMap<String, String>,
    ) -> Option<(&'s Relation, Vec<(usize, String)>)> {
        let StmtKind::Relation(rel) = &st.kind else { return None };
        let w = rel.form.written().filter(|w| may_use(w))?;
        let mut found: Vec<(usize, String)> = Vec::new();
        for (i, r) in w.ops.iter().enumerate() {
            let Some((abs, rest)) = self.look(alias).raw(r, sc)
                .filter(|(abs, _)| self.sets.made.contains_key(abs)) else { continue };
            if rest.is_empty() {
                found.push((i, abs));
            } else if names_surface(&rest) {
                // a set's surface (`S.surface`): the set with each bound an equality, a set of its
                // own (#214: a point on a side grown, where a topping leaves a crown's flank)
                let surface = self.surface_of(&abs, alias);
                found.push((i, surface));
            }
        }
        // a set drawn as an element is one, and a point is put on it as on any (#105) — but for
        // a derivative, which reads the body's rows
        let element = matches!(found.as_slice(),
                [(_, abs)] if self.sets.lowered.get(abs).is_some_and(|f| f.answers(&w.word.text)))
            && w.args.is_empty()
            && rel.along.is_none() && sc.twin().is_none();
        (!found.is_empty() && !element).then_some((rel, found))
    }

    /// `p in layout.side`, where `layout` declares a `side` of its own, is a point in that: the
    /// notation took the `.side` off as a face's, before any name was known.
    fn named_side(&mut self, read: &[bool]) {
        use crate::syntax::{Lowered, Name, Seg};
        let sided = |w: &Written| w.lowered == Lowered::Side && w.ops.len() == 2;
        let side = |r: &Ref| {
            let mut r = r.clone();
            r.path.push(Seg::Field(Name { text: "side".into(), span: r.span }));
            r
        };
        if !self.out.iter().enumerate().any(|(i, (st, ..))|
            read.get(i) != Some(&true) && written_of(st).is_some_and(sided)) {
            return;
        }
        let alias = super::resolve::Lazy::new(self);
        let found: BTreeSet<usize> = self.out.iter().enumerate().filter_map(|(i, (st, _, sc))| {
            let w = written_of(st).filter(|w| sided(w))?;
            let (abs, rest) = self.look(&alias).find(&side(&w.ops[1]), sc)?;
            // (a key is no name of the source's, but one in a copy of a `repeat` stands under one)
            let own = !abs.rsplit('.').next().is_some_and(|last| last.contains('#'));
            (rest.is_empty() && own && self.names.contains(&abs)).then_some(i)
        }).collect();
        drop(alias);
        for (i, (st, ..)) in self.out.iter_mut().enumerate() {
            if let (true, StmtKind::Relation(r)) = (found.contains(&i), &mut st.kind) {
                if let Some(w) = r.form.written_mut() {
                    w.ops[1] = side(&w.ops[1]);
                    w.lowered = Lowered::Set;
                }
            }
        }
    }

    /// **What a point is in, told once every name is known** (#1922): `p in inst.l`, `l` a line, a
    /// circle, an arc, a curve, an axis or a plane, is the contact `p coincident inst.l`, which
    /// `syntax::notation` could not tell from a region's side by its spelling — in a statement and
    /// in the body of each set made, whose shape is then read again.  A frame that is no plane, a
    /// solid, a set and a point stay as they were read, for their own readers to say.
    ///
    /// And `p coincident l`, as the source wrote it, is refused where it stands (`Written::retired`),
    /// before a passage reads it as the contact it was.  `standing`, in a round of set
    /// uses: the aliases as they are, and which statements an earlier round read and left.  Those
    /// are asked no more, nor is a set's body one round has asked (`Site::told`), so a long chain
    /// of sets is read once and not once a round (#1951).
    pub(super) fn memberships(&mut self, standing: Option<(&BTreeMap<String, String>, &[bool])>) {
        use crate::syntax::Lowered;
        let put = |w: &Written, cmp: Cmp| w.lowered == Lowered::Set && w.member() == Some(cmp);
        let member = |w: &Written| put(w, Cmp::Le);
        let beyond = |w: &Written| put(w, Cmp::Ge);
        let like = |w: &Written| w.lowered == Lowered::Like && w.ops.len() == 2;
        let read = standing.map_or(&[][..], |(_, read)| read);
        let left = |i: usize| read.get(i) == Some(&true);
        self.named_side(read);
        // the operands whose kinds tell it
        fn asked<'s>(st: &'s Stmt, asks: &dyn Fn(&Written) -> bool, out: &mut Vec<&'s Ref>) {
            match &st.kind {
                StmtKind::Block(b) => b.stmts().for_each(|st| asked(st, asks, out)),
                _ => out.extend(written_of(st).filter(|w| asks(w)).into_iter().flat_map(|w| &w.ops)),
            }
        }
        let asks = |w: &Written| member(w) || like(w) || beyond(w);
        let mut wanted: Vec<(&Ref, &Scope)> = Vec::new();
        for (_, (st, _, sc)) in self.out.iter().enumerate().filter(|(i, _)| !left(*i)) {
            wanted.extend(written_of(st).filter(|w| asks(w)).into_iter().flat_map(|w| &w.ops)
                .map(|r| (r, sc)));
        }
        let untold_sets = standing.is_none() || self.sets.told != self.sets.made.len();
        for site in self.sets.made.values().filter(|s| untold_sets && !s.told) {
            let mut refs = Vec::new();
            site.lit.body.iter().for_each(|st| asked(st, &asks, &mut refs));
            wanted.extend(refs.into_iter().map(|r| (r, &site.scope)));
        }
        if wanted.is_empty() {
            return self.all_told(standing.is_some());
        }
        let lazy = super::resolve::Lazy::new(self);
        let alias: &dyn super::resolve::Aliases = match standing { Some((t, _)) => t, None => &lazy };
        // each operand by where its name is read, what it reaches past what declares it
        let mut found: BTreeMap<(String, String), (String, Vec<String>)> = BTreeMap::new();
        let mut roots: BTreeSet<String> = BTreeSet::new();
        let mut formals: BTreeSet<(String, String)> = BTreeSet::new();
        for &(r, sc) in &wanted {
            let key = (sc.prefix().to_string(), ref_text(r));
            if found.contains_key(&key) {
                continue;
            }
            // a closed curve given to a `face` formal is read as the face it bounds (`bounded_faces`)
            if self.face_formal(r, sc) {
                formals.insert(key);
                continue;
            }
            let Some((abs, rest)) = self.look(alias).find(r, sc) else { continue };
            if self.sets.made.contains_key(&abs) {
                continue;
            }
            roots.insert(abs.clone());
            found.insert(key, (abs, rest));
        }
        let kinds: BTreeMap<&str, (crate::model::EntKind, bool)> = self.out.iter()
            .filter_map(|(st, ..)| match &st.kind {
                StmtKind::Decl(d) =>
                    Some((d.name.key().text.as_str(), (d.kind, d.bare))),
                _ => None,
            }).filter(|(k, _)| roots.contains(*k)).collect();
        // a reading, `w := skin at s`, is of what it is read from, and is written out every way it may
        // be till that is told: no kind yet
        let untold: BTreeSet<&str> = self.out.iter().filter(|(_, _, sc)| sc.reading.is_some())
            .filter_map(|(st, ..)| match &st.kind {
                StmtKind::Decl(d) => Some(d.name.key().text.as_str()),
                _ => None,
            }).collect();
        use crate::model::EntKind as K;
        // **a face of a solid reached by its path** is the face, bounded by its edges, as a formal
        // declared `face` is: a set's point is on it, and `F.side` is the side its material is on
        let faces: BTreeSet<(String, String)> = found.iter().filter(|(_, (abs, rest))| {
            let solid = kinds.get(abs.as_str()).is_some_and(|k| k.0 == K::Solid)
                || self.standard.given.gives(abs);
            solid && !rest.is_empty() && !rest.iter().any(|m| Member::of(m).is_some()
                || matches!(m.as_str(), "faces" | "edges" | "sharp"))
        }).map(|(key, _)| key.clone()).collect();
        let known: BTreeMap<(String, String), K> = found.into_iter().filter_map(|(key, (abs, rest))| {
            if untold.contains(abs.as_str()) {
                return None;
            }
            let own = kinds.get(abs.as_str()).copied();
            let kind = own.map(|(k, _)| k).or_else(|| self.datum_kind(&abs))
                .and_then(|k| super::resolve::past(k, &rest).ok());
            // a frame declared bare is a plane or none by what the drawing says of it
            let bare = rest.is_empty() && own.is_some_and(|o| o.1);
            kind.filter(|_| !bare).map(|k| (key, k))
        }).chain(formals.into_iter().map(|key| (key, K::Face))).collect();
        if known.is_empty() && faces.is_empty() {
            return self.all_told(standing.is_some());
        }
        let mut refused: Vec<(Span, String)> = Vec::new();
        // `bound`, in a set's body, is the point it is about
        let mut tell = |w: &mut Written, prefix: &str, bound: Option<&str>| {
            let kind = |r: &Ref| match bound {
                Some(q) if ref_text(r) == q => Some(K::Point),
                _ => known.get(&(prefix.to_string(), ref_text(r))).copied(),
            };
            // two points, or two lines, are like things: said here, before a reader of a side takes
            // them for solids
            let own = |r: &Ref| !r.root.text.contains('#');
            if member(w) && w.args.is_empty() && bound.is_none() && w.ops.iter().all(own) {
                let two = (kind(&w.ops[0]), kind(&w.ops[1]));
                if let (Some(a), Some(b)) = two {
                    if let Some(m) = w.like_things(a, b) {
                        refused.push((w.word.span, m));
                        w.to_contact();
                        w.lowered = Lowered::No;
                        return false;
                    }
                }
            }
            let face = |r: &Ref| faces.contains(&(prefix.to_string(), ref_text(r)));
            if bound.is_some() && beyond(w) && face(&w.ops[1]) {
                refused.push((w.word.span, format!("a face has no inside, so no point is outside it: \
                    off the side its material is on is `{} not in {}.side`", ref_text(&w.ops[0]),
                    public_path(&ref_text(&w.ops[1])))));
                w.lowered = Lowered::Side;
                return false;
            }
            if member(w) && (kind(&w.ops[1]).is_some_and(K::holds_points)
                || bound.is_some() && face(&w.ops[1])) {
                w.to_contact();
                return true;
            }
            let two = w.ops.get(..2).filter(|_| like(w)).map(|o| (kind(&o[0]), kind(&o[1])));
            if let Some((Some(a), Some(b))) = two {
                let why = w.retired(a, b);
                // judged, and asked no more: between two like things it is the contact it says
                w.lowered = Lowered::No;
                if let Some(m) = why {
                    refused.push((w.word.span, m));
                    w.lowered = Lowered::Set;
                    // and read on as the membership it names, the point or the line first
                    if b == K::Point || a == K::Frame {
                        w.ops.swap(0, 1);
                    }
                }
            }
            false
        };
        fn told(st: &mut Stmt, tell: &mut dyn FnMut(&mut Written) -> bool) -> bool {
            match &mut st.kind {
                StmtKind::Block(b) => b.body.iter_mut().fold(false, |any, st| told(st, tell) | any),
                StmtKind::Relation(r) => r.form.written_mut().is_some_and(tell),
                _ => false,
            }
        }
        for (_, (st, _, sc)) in self.out.iter_mut().enumerate().filter(|(i, _)| !left(*i)) {
            if !told(st, &mut |w| tell(w, sc.prefix(), None)) {
                continue;
            }
            // a word's own point placed so is how the word makes it, whatever is claimed of it
            let placing = sc.pred.written.is_some_and(|id|
                self.words.placing.contains(&(id, sc.prefix().to_string())));
            if let (true, StmtKind::Relation(r)) = (placing, &mut st.kind) {
                r.claim = false;
            }
        }
        for site in self.sets.made.values_mut().filter(|s| untold_sets && !s.told) {
            let prefix = site.scope.prefix().to_string();
            let bound = site.lit.bound.text.clone();
            let any = site.lit.body.iter_mut()
                .fold(false, |any, st| told(st, &mut |w| tell(w, &prefix, Some(&bound))) | any);
            if any {
                let beside = site.shape.beside.take();
                site.shape = BodyShape { beside, ..BodyShape::of(&site.lit) };
            }
        }
        self.all_told(standing.is_some());
        for (at, m) in refused {
            self.once(Code::E040, at, m);
        }
    }

    /// Every set made so far asked what its points are in, where a round of uses asked it.
    fn all_told(&mut self, round: bool) {
        if round && self.sets.told != self.sets.made.len() {
            self.sets.made.values_mut().for_each(|s| s.told = true);
            self.sets.told = self.sets.made.len();
        }
    }

    /// Expand every use of a set, each where the walk met it, until none is left.  A use's
    /// expansion may hold a use of another set (a set defined over one), so this runs in rounds,
    /// one for each set of a chain.  None goes round to itself (`Walk::set_rings`), and a family
    /// that calls itself is ended by `MAX_DEPTH`, each call standing deeper than the one it is
    /// read from: what reaches `MAX_SETS` is a longer chain than is read, and is said so.
    pub(super) fn expand_sets(&mut self) {
        self.register_ranging();
        if self.sets.made.is_empty() {
            return;
        }
        self.set_reads(&self.alias_table());
        self.sets.applying = true;
        self.expand_set_uses();
        self.sets.applying = false;
    }

    /// `expand_sets`' rounds, while every set made is made inside a use.
    fn expand_set_uses(&mut self) {
        let mut table = super::resolve::Tabled::default();
        // which of the walk's statements a round has read and left as they are: what one names is
        // made by then, so no later round reads it otherwise (#1951)
        let mut read: Vec<bool> = Vec::new();
        let access = self.access_now(&super::resolve::Lazy::new(self));
        for round in 0..=MAX_SETS {
            // no word a set is used by, no table to build: the last round is usually this
            let words = |st: &Stmt| match &st.kind {
                StmtKind::Relation(r) => r.form.written()
                    .is_some_and(|w| may_use(w) || w.word.text == "distance"),
                StmtKind::Measured(_) => true,
                _ => false,
            };
            read.resize(self.out.len(), false);
            if !self.out.iter().zip(&read).any(|((st, _, _), &read)| !read && words(st)) {
                return;
            }
            self.alias_table_on(&mut table);
            self.bounded_faces(Some(&table.alias));
            // what the last round's uses made, and at first what has been settled since
            self.memberships(Some((&table.alias, &read)));
            self.alias_table_on(&mut table);
            let alias = &table.alias;
            let out = std::mem::take(&mut self.out);
            let mut next = super::emitted::Emitted::default();
            let mut any = false;
            // some points of sets ([0.212]): each binder a point the set's is read with
            let refused = self.register_binders(&out, alias);
            let mut rest = out.into_held();
            let mut were = std::mem::take(&mut read).into_iter();
            while let Some(mut one) = rest.next() {
                read.resize(next.len(), false);
                let was = were.next() == Some(true);
                // what uses a set is a relation or a measurement: any other statement is as it was
                if was || !matches!(one.0.kind, StmtKind::Relation(_) | StmtKind::Measured(_))
                    // or uses a set whose body reads what is not there, said there (#1917)
                    || self.uses_broken(&one.0.kind, &one.2, alias)
                    // or reads what it was not given, said where every name is resolved (§8.3)
                    || self.reads_past(&one.0.kind, &one.2, &access, alias)
                {
                    next.push_held(one);
                    read.push(true);
                    continue;
                }
                let (st, path, sc) = &mut *one;
                if !self.binding(st, sc, alias, &refused) {
                    any = true;
                    continue;
                }
                // the notation of sets, read against what its operand is (#783)
                if !self.notation(st, sc, alias) {
                    self.refuse_at(&st.kind, sc, alias);
                    any = true;
                    continue;
                }
                let (st, path, sc) = (&*st, path.as_slice(), &*sc);
                let errors = self.sets.errors;
                // a set measured from, or where one ends (#183 F2, F7): a point of its own
                // — or outside a set no bound of its own turns round (#737)
                let aside = self.measured_sets(st, path, sc, alias);
                if let Some(made) = aside.or_else(|| self.complement(st, path, sc, alias)) {
                    any = true;
                    match round {
                        MAX_SETS => self.too_deep(st, path, sc, alias),
                        _ => next.extend(made),
                    }
                    continue;
                }
                let Some((rel, found)) = self.set_use(st, sc, alias) else {
                    next.push_held(one);
                    read.push(true);
                    continue;
                };
                any = true;
                if round == MAX_SETS {
                    self.too_deep(st, path, sc, alias);
                    continue;
                }
                let pair = found.len() == 2
                    && rel.form.written().is_some_and(|w| w.word.text == "tangent");
                if found.len() > 1 && !pair {
                    let m = "`in`, `not in` and `distance` relate a set to a point, and \
                             `tangent` a set's boundary to a line or to another at a point";
                    self.once(Code::E040, st.span, m);
                    continue;
                }
                // a region has no surface to touch (§6.21) — by a line, a plane or a set alike
                let tangent = rel.form.written().filter(|w| w.word.text == "tangent");
                let bounded = found.iter().find(|(_, abs)| self.sets.made[abs].shape.region);
                if let (Some(w), Some((_, abs))) = (tangent, bounded) {
                    let m = format!("`{}` is a region, and has no surface to touch: touch the set \
                                     it is bounded by", public_path(abs));
                    self.once(Code::E040, w.word.span, m);
                    continue;
                }
                self.aside.held = next.len() + rest.len();
                let su = self.set_use_of(st, rel, path, sc, found);
                self.note_made_of(&su, alias);
                // one set touched at a point: by a plane, the one thing that can be
                let touch = !pair && su.w.word.text == "tangent" && !su.w.args.is_empty();
                self.sets.cut = false;
                if su.found.iter().any(|(_, abs)| self.ends_nowhere(abs)) {
                    // said, and nothing of it made
                } else if pair {
                    self.expand_pair(&su);
                } else if reaches(su.w) {
                    // a distance from a set, or a side of one grown (F4)
                    self.expand_reach(&su, alias);
                } else if touch {
                    self.expand_touch(&su);
                } else if let Some(members) = self.shell_members(su.set().1, alias) {
                    // the inside of a closed shell (#953): recorded, its body never applied
                    let abs = su.set().1.to_string();
                    self.enclose(&su, members, &abs, alias);
                } else {
                    self.expand_use(&su, alias);
                }
                if self.sets.cut {
                    self.unplaced(su.w, sc, alias);
                }
                if self.sets.errors > errors {
                    self.refuse_at(&st.kind, sc, alias);
                }
                next.append(&mut self.out);
                self.aside.held = 0;
            }
            self.out = next;
            if !any {
                return;
            }
        }
    }

    /// The point a solid's set is read at that `r` names, where it names one.
    fn solids_point(&self, r: &Ref, sc: &Scope, alias: &BTreeMap<String, String>) -> Option<String> {
        self.look(alias).raw(r, sc)
            .filter(|(p, rest)| rest.is_empty() && self.sets.of_solids.contains(p)).map(|(p, _)| p)
    }

    /// The points sets are read at that `k`, refused, is stated of (`Expansion::refused`).
    fn refuse_at(&mut self, k: &StmtKind, sc: &Scope, alias: &BTreeMap<String, String>) {
        let refs: Vec<&Ref> = match k {
            StmtKind::Relation(r) => r.form.written().into_iter().flat_map(|w| &w.ops).collect(),
            StmtKind::Measured(m) => m.refs().into_iter().collect(),
            _ => return,
        };
        let points: Vec<String> = refs.into_iter()
            .filter_map(|r| self.look(alias).raw(r, sc))
            .filter(|(abs, rest)| rest.is_empty() && self.sets.probes.contains(abs))
            .map(|(abs, _)| abs).collect();
        self.sets.refused.extend(points);
    }

    /// The use of a set `st`, met in the last round there is, said at the document's statement.
    fn too_deep(&mut self, st: &Stmt, path: &[PathStep], sc: &Scope,
                alias: &BTreeMap<String, String>) {
        let m = format!("the sets this reads are more than {MAX_SETS} deep, each defined over the \
                         next");
        self.once(Code::E103, self.documents_own(st.span, path), m);
        if let StmtKind::Relation(r) = &st.kind {
            self.unplaced(r.form.written().expect("a set's use is written"), sc, alias);
        }
    }

    /// A use of a set cut off at a limit, said: the point it puts in the set, where no drawing
    /// places it, is left unmade with the solid read at it (`Walk::unmade_by_refusal`), so nothing
    /// says the solid is no region (#1951).
    fn unplaced(&mut self, w: &Written, sc: &Scope, alias: &BTreeMap<String, String>) {
        let points: Vec<String> = w.ops.iter().filter_map(|r| self.look(alias).raw(r, sc))
            .filter(|(p, rest)| rest.is_empty() && self.sets.probes.contains(p))
            .map(|(p, _)| p).collect();
        for p in points {
            self.sets.unplaced.extend(p.strip_suffix(keys::probe("").as_str()).map(String::from));
            self.sets.unplaced.insert(p);
        }
    }

    /// **The notation of sets, against a set** (#783): what a statement written in it says once its
    /// operand is known to be a set (`syntax::notation` lowered it knowing only its spelling).
    ///
    /// * `p in S`, `S` no region (a sphere, a circle, any set whose body bounds no number): the
    ///   set's statements at `p` as written — `coincident`, a point on it.  No number of it is read
    ///   as a bound unasked (the retired one-number rule), and `p not in S` is refused: a set with
    ///   no inside has no outside to be in.
    /// * `p distance(d) S`, no side said: the ordinary distance from the set, nothing inside it —
    ///   from a region's surface on its outside (`side: outside`).  From a set with no inside it
    ///   has a root either side, and is refused.
    /// * `p coincident S` written so, the retired spelling of `p in S`, is refused naming it; so is
    ///   `side:` on a distance from a set with an inside, but for a sheet's (#645), which has two
    ///   sides and no inside (`expand_reach`).
    ///
    /// Whether it stands: not where it is refused.
    fn notation(&mut self, st: &mut Stmt, sc: &Scope, alias: &BTreeMap<String, String>)
        -> bool {
        let StmtKind::Relation(r) = &mut st.kind else { return true };
        let Some(w) = r.form.written_mut() else { return true };
        if !matches!(w.word.text.as_str(), "inside" | "outside" | "coincident" | "distance")
            || w.ops.len() != 2
        {
            return true;
        }
        let word = w.word.text.clone();
        let set = w.ops.iter().enumerate().find_map(|(k, o)| {
            let (abs, rest) = self.look(alias).raw(o, sc)?;
            (rest.is_empty() && self.sets.made.contains_key(&abs)).then_some((k, abs))
        });
        let Some((k, abs)) = set else { return true };
        let region = self.sets.made[&abs].shape.region;
        // one written in place by its text, never the key it is hoisted under (#1935)
        let name = if abs.contains('#') { self.set_written(&w.ops[k]) } else { public_path(&abs) };
        let at = w.word.span;
        // at a solid's point, in or out of one, the surface is refused as the kind it is (#1954,
        // `regions::bounds_nothing`)
        let solids = k == 1 && !region && self.solids_point(&w.ops[0], sc, alias).is_some();
        if matches!(word.as_str(), "outside" | "coincident") && w.lowered.any() && solids
            && w.sel("side").is_none()
        {
            let StmtKind::Relation(r) = &mut st.kind else { unreachable!("a set's use") };
            let w = r.form.written_mut().expect("a set's use is written");
            w.word.text = "coincident".to_string();
            w.args.clear();
            return true;
        }
        let no_inside = format!("`{name}` has no inside, so nothing is outside it: a point not in \
            a region is `p not in R` — the ball `std.sets.Ball(c, r)`, not the sphere");
        match word.as_str() {
            // a set that says nothing of its point is refused as that (`region_body`), and as no surface
            "inside" if !region && solids && !self.sets.made[&abs].lit.body.iter().any(relates) => {}
            _ if k == 1 && !region && w.member().is_some() => {
                if w.member() == Some(Cmp::Ge) {
                    self.once(Code::E040, at, no_inside);
                    return false;
                }
                w.to_contact();
            }
            "coincident" if !w.lowered.any() && k == 1 && !w.ops[0].root.text.contains('#') => {
                let m = format!("`coincident` against a set is retired (#783): a point in `{name}` \
                    is `p in {name}`, and on a region's surface `p in boundary({name})`");
                self.once(Code::E040, at, m);
                return false;
            }
            "distance" if w.sel("side").is_none() && w.sel("along").is_none() => {
                if !region {
                    let m = format!("`{name}` has no inside, so a distance from it has a root \
                        either side: measure from the region it bounds (`p distance(d) R`) or \
                        from what is not in that (`p distance(d) {{ q | q not in R }}`)");
                    self.once(Code::E040, at, m);
                    return false;
                }
                outside_side(w);
            }
            _ => {}
        }
        true
    }

    /// A `distance` from a region with no `side:` said, written in the notation of sets (#783):
    /// the ordinary distance, nothing inside it (`outside_side`).
    fn ordinary_distance(&self, w: &mut crate::syntax::Written, sc: &Scope,
                         alias: &BTreeMap<String, String>) {
        if w.word.text != "distance" || w.ops.len() != 2 || w.sel("side").is_some()
            || w.sel("along").is_some()
        {
            return;
        }
        let region = w.ops.iter().any(|o| self.look(alias).raw(o, sc).is_some_and(|(abs, rest)|
            rest.is_empty() && self.sets.made.get(&abs).is_some_and(|site| site.shape.region)));
        if region {
            outside_side(w);
        }
    }

    /// **Every point of a drawn curve, or some** (#74): each point a statement binds along one,
    /// registered (`Expansion::ranging`), the bounds it states read as any relation is.
    fn register_ranging(&mut self) {
        use crate::syntax::Binds;
        let along = |st: &Stmt| written_of(st).and_then(Written::bound_by)
            .filter(|&by| by != Binds::Set);
        if !self.out.iter().any(|(st, _, _)| along(st).is_some()) {
            return;
        }
        let alias = self.alias_table();
        let mut found = Vec::new();
        for (st, _, sc) in self.out.iter() {
            let (Some(by), Some(w)) = (along(st), written_of(st)) else { continue };
            for (var, domain) in w.binders() {
                let r = Ref { root: var.clone(), path: Vec::new(), span: var.span };
                if let Some((abs, rest)) = self.look(&alias).raw(&r, sc) {
                    if rest.is_empty() {
                        found.push((abs, (by == Binds::Every, domain.span, st.id)));
                    }
                }
            }
        }
        self.sets.ranging.extend(found);
    }

    /// **Some points of sets** ([0.212]): each relation the parser gave binders (`OpArg::Some`)
    /// in this round's statements, its binders registered — each a point the body declared beside
    /// the relation with its membership of its set, made a probe (a point a region solid's terms
    /// are read at, never a row), with the statement binding it under the use that applied it
    /// (`Expansion::binders`) — before any statement is read, since a binder's membership stands
    /// before the relation binding it.  The set's own point must be one a solid reads: a drawn
    /// point's `some` is refused, since no row says which point of the set it would be; the
    /// relation refused is returned, to be dropped where it stands.
    fn register_binders(&mut self, out: &super::emitted::Emitted,
                        alias: &BTreeMap<String, String>) -> BTreeSet<(u32, String)> {
        let mut refused = BTreeSet::new();
        for (st, _, sc) in out.iter() {
            let StmtKind::Relation(r) = &st.kind else { continue };
            let Some(w) = r.form.written().filter(|w| w.binds()) else { continue };
            // of a drawn curve's points (#74), no set's (`register_ranging`)
            if w.bound_by() != Some(crate::syntax::Binds::Set) {
                continue;
            }
            let owner = w.ops.first().and_then(|p| self.look(alias).raw(p, sc))
                .filter(|(p, rest)| rest.is_empty() && self.sets.probes.contains(p))
                .map(|(p, _)| p);
            let Some(owner) = owner else {
                let m = "some points of sets are read where a solid reads its set's point: in the \
                         body of a set a solid is made of, `solid({ p | some q in A: p in \
                         Segment(c, q) })`";
                self.once(Code::E040, w.word.span, m);
                refused.insert((st.id.0, sc.prefix().to_string()));
                continue;
            };
            // the points one quantifier binds, under the use that applied it
            let group = format!("{}#{}", sc.prefix(), sc.pred.written.unwrap_or(st.id).0);
            for (var, domain) in w.binders() {
                // **a line is the infinite line** (#1922), no set a solid is made of the points of
                let line = self.look(alias).raw(domain, sc)
                    .is_some_and(|(abs, rest)| rest.is_empty() && out.iter().any(|(st, ..)| matches!(
                        &st.kind, StmtKind::Decl(d) if d.kind == crate::model::EntKind::Line
                            && d.name.key().text == abs)));
                if line {
                    let l = ref_text(domain);
                    let m = format!("`{l}` is the whole of a line, which runs on both ways: `some \
                        {} in std.sets.Segment(a, b)` is the piece of it between two points, \
                        `std.sets.Segment({l}.p1, {l}.p2)` the piece drawn", var.text);
                    self.once(Code::E040, domain.span, m);
                    refused.insert((st.id.0, sc.prefix().to_string()));
                    continue;
                }
                let r = Ref { root: var.clone(), path: Vec::new(), span: var.span };
                match self.look(alias).raw(&r, sc) {
                    Some((abs, rest)) if rest.is_empty() => {
                        if !self.sets.binders.contains_key(&abs) {
                            self.sets.probes.push(abs.clone());
                            self.sets.read_as(&owner, &abs);
                            self.sets.binders.insert(abs, (group.clone(), owner.clone()));
                        }
                    }
                    _ => {
                        let m = format!("`{}`, a point `some` binds, names nothing here", var.text);
                        self.once(Code::E101, var.span, m);
                        refused.insert((st.id.0, sc.prefix().to_string()));
                    }
                }
            }
        }
        refused
    }

    /// A statement read as some points of sets bind it ([0.212]): a relation that binds them, its
    /// binders put aside (`register_binders` read them), and a binder's membership of its set, each
    /// applied held — its point's equalities stated as bounds at their numbers, as a set measured
    /// from is (#192), since each is read at a point no row places.  Whether it stands: not one
    /// refused.
    fn binding(&self, st: &mut Stmt, sc: &mut Scope, alias: &BTreeMap<String, String>,
               refused: &BTreeSet<(u32, String)>) -> bool {
        // a document binding no point pays nothing here
        if self.sets.binders.is_empty() && refused.is_empty() {
            return true;
        }
        let StmtKind::Relation(r) = &mut st.kind else { return true };
        let Some(w) = r.form.written_mut() else { return true };
        if w.binds() {
            if refused.contains(&(st.id.0, sc.prefix().to_string())) {
                return false;
            }
            w.args.retain(|a| !matches!(a, crate::syntax::OpArg::Some { .. }));
            sc.pred.held = true;
            return true;
        }
        let bound = w.ops.first().and_then(|p| self.look(alias).raw(p, sc))
            .is_some_and(|(p, rest)| rest.is_empty() && self.sets.binders.contains_key(&p));
        if bound {
            sc.pred.held = true;
        }
        true
    }

    /// **Outside a set** (#737 P3): `p outside S` where `S`'s body is several statements, an
    /// interval or several numbers — so no one bound of it turns round — is outside the set as
    /// its own point says it: a hidden point, keyed by the statement (`#{stmt}.c`), where `S`'s
    /// body is applied (`inner coincident S`), and the statement made `p outside inner`, which the
    /// elaborator reads at a region solid's point as the complement of what holds at `inner`
    /// (`model::RegionShape::Outside`).  So the outside of a conjunction is the union of its
    /// statements' outsides: `{ p | p outside { q | q outside a; q outside b } }` is `a` and `b`
    /// together.  `None` for any other statement.
    fn complement(
        &mut self,
        st: &Stmt,
        path: &[PathStep],
        sc: &Scope,
        alias: &BTreeMap<String, String>,
    ) -> Option<Vec<(Stmt, Vec<PathStep>, Scope)>> {
        let StmtKind::Relation(r) = &st.kind else { return None };
        let w = r.form.written()?;
        // as written, or as a set's body holds it (`Written::lower_side`)
        let outside = matches!(w.side(), Some((Cmp::Ge, None)));
        if !outside || r.along.is_some() || sc.twin().is_some() {
            return None;
        }
        let [p, s] = w.ops.as_slice() else { return None };
        // the point a region solid reads (its probe, or one a complement made): a drawn point
        // outside such a set is refused as ever, since no one root of it is outside
        let point = self.look(alias).raw(p, sc)
            .filter(|(p, rest)| rest.is_empty() && self.sets.probes.contains(p))
            .map(|(p, _)| p)?;
        let (abs, rest) = self.look(alias).raw(s, sc)?;
        if !rest.is_empty() {
            return None;
        }
        let site = self.sets.made.get(&abs)?;
        // a set whose one bound turns round is outside in place, as ever
        let mut body = site.lit.body.clone();
        if region_body(&mut body, &site.shape, crate::syntax::Cmp::Ge, "outside", w.word.span,
                       &abs).is_ok() {
            return None;
        }
        let id = sc.pred.written.unwrap_or(st.id).0;
        let local = keys::outside(id);
        let key = format!("{}{local}", sc.prefix());
        self.names.insert(key.clone());
        self.sets.probes.push(key.clone());
        let solids = self.sets.of_solids.contains(&point);
        self.sets.read_as(&point, &key);
        let at = st.span;
        let mut out = Vec::new();
        let point = probe(key, Span::at(at.lo as usize));
        out.push((Stmt { kind: StmtKind::Decl(point), ..st.clone() }, path.to_vec(), sc.clone()));
        let on = crate::syntax::Written {
            word: Name { text: "coincident".to_string(), span: at },
            fixity: Infix,
            ops: vec![Ref::new(&local), s.clone()],
            args: Vec::new(),
            span: at,
            rates: Vec::new(),
            lowered: crate::syntax::Lowered::No,
        };
        let mut usc = sc.clone();
        // (an equality there is a surface a solid is kept out of, refused as one it is kept within, #1954)
        usc.pred.held |= !solids;
        usc.prefixes.insert(0, keys::outside_prefix(sc.prefix(), id));
        if !usc.prefixes.iter().any(|p| p.is_empty()) {
            usc.prefixes.push(String::new());
        }
        let rel = Relation::of(RelationForm::Written(on));
        out.push((Stmt { kind: StmtKind::Relation(rel), ..st.clone() }, path.to_vec(), usc));
        let mut st = st.clone();
        if let StmtKind::Relation(r) = &mut st.kind {
            if let Some(w) = r.form.written_mut() {
                let at = w.ops[1].span;
                w.ops[1] = Ref { root: Name { text: local, span: at }, path: Vec::new(), span: at };
                w.word.text = "outside".to_string();
                w.args.clear();
            }
        }
        out.push((st, path.to_vec(), sc.clone()));
        Some(out)
    }

    /// **A set measured from** (#183 F2): `distance(p, S)` in a bound on measurements, and `p
    /// inside S.ends` (F7), each set given a hidden point of its own, keyed by the statement and
    /// the set (`#{stmt}.m{k}`), where `S`'s body is applied (`inner coincident S`) — so its
    /// bounds are the set's conditions, a term of the region it is measured in reads them
    /// (`model::Target::Set`), and the measurement names the point in the set's place.  `None`
    /// where the statement measures no set.
    fn measured_sets(
        &mut self,
        st: &Stmt,
        path: &[PathStep],
        sc: &Scope,
        alias: &BTreeMap<String, String>,
    ) -> Option<Vec<(Stmt, Vec<PathStep>, Scope)>> {
        let set_of = |me: &Self, r: &Ref| -> Option<(String, Vec<String>)> {
            let (abs, rest) = me.look(alias).raw(r, sc)?;
            me.sets.made.contains_key(&abs).then_some((abs, rest))
        };
        // the sets the statement reads, by the reference as written: a measurement's argument
        // (a set, or a set's surface, `S.surface`), or the operand `S.ends`
        let mut sets: Vec<(String, Ref)> = Vec::new();
        let mut surfaces: BTreeMap<String, String> = BTreeMap::new();
        let mut member = None;
        match &st.kind {
            StmtKind::Measured(m) => {
                for r in m.lhs.measures().into_iter().chain(m.rhs.measures()).flat_map(|x| x.refs()) {
                    let Some((abs, rest)) = set_of(self, r) else { continue };
                    let text = crate::syntax::ref_text(r);
                    let surface = names_surface(&rest);
                    if (rest.is_empty() || surface) && !sets.iter().any(|(t, _)| *t == text) {
                        if surface {
                            surfaces.insert(text.clone(), self.surface_of(&abs, alias));
                        }
                        sets.push((text, r.clone()));
                    }
                }
            }
            StmtKind::Relation(r) => {
                let w = r.form.written()?;
                let [_, s] = w.ops.as_slice() else { return None };
                // `S.ends`, `S.reach`: the member, where `S` is a set and declares no name so (below)
                let m = match s.path.last() {
                    Some(Seg::Field(f)) => Member::of(&f.text).filter(|m| m.of_edge()),
                    _ => None,
                };
                if m.is_none() || w.side().is_none() {
                    return None;
                }
                member = m;
                // a name declared as written is itself, whatever it is called
                if self.look(alias).raw(s, sc).is_some_and(|(_, r)| r.is_empty()) {
                    return None;
                }
                let mut set = s.clone();
                set.path.pop();
                set_of(self, &set).filter(|(_, rest)| rest.is_empty())?;
                sets.push((crate::syntax::ref_text(&set), set));
            }
            _ => return None,
        }
        if sets.is_empty() {
            return None;
        }
        let in_solid = !self.faced.is_empty() && self.in_solid(st, sc, alias);
        let mut out = Vec::new();
        let mut named: BTreeMap<String, String> = BTreeMap::new();
        // the statement as written, which an application's stamp does not hide: two statements
        // of one body stamped alike stay apart
        let id = sc.pred.written.unwrap_or(st.id).0;
        for (k, (name, written)) in sets.iter().enumerate() {
            let local = keys::measured(id, k);
            let key = format!("{}{local}", sc.prefix());
            self.names.insert(key.clone());
            if in_solid {
                self.sets.measured.insert(key.clone());
            }
            self.sets.probes.push(key.clone());
            let at = st.span;
            let point = probe(key, Span::at(at.lo as usize));
            out.push((Stmt { kind: StmtKind::Decl(point), ..st.clone() }, path.to_vec(), sc.clone()));
            let set = match surfaces.get(name) {
                // a set's surface, made beside it, by its absolute name
                Some(abs) => Ref { root: Name { text: abs.clone(), span: at }, path: Vec::new(), span: at },
                None => {
                    let root = Name { span: at, ..written.root.clone() };
                    Ref { root, path: written.path.clone(), span: at }
                }
            };
            let on = crate::syntax::Written {
                word: Name { text: "coincident".to_string(), span: at },
                fixity: Infix,
                ops: vec![Ref::new(&local), set],
                args: Vec::new(),
                span: at,
                rates: Vec::new(),
                lowered: crate::syntax::Lowered::No,
            };
            let rel = Relation::of(RelationForm::Written(on));
            // applied under a prefix of its own, so two sets one statement measures from bind
            // their points apart
            let mut usc = sc.clone();
            usc.pred.held = true;
            usc.prefixes.insert(0, keys::measured_prefix(sc.prefix(), id, k));
            if !usc.prefixes.iter().any(|p| p.is_empty()) {
                usc.prefixes.push(String::new());
            }
            out.push((Stmt { kind: StmtKind::Relation(rel), ..st.clone() }, path.to_vec(), usc));
            named.insert(name.clone(), local);
        }
        let mut st = st.clone();
        match &mut st.kind {
            // each measurement naming a set names its point instead, in the reference's place
            StmtKind::Measured(m) => {
                for x in m.lhs.measures_mut().into_iter().chain(m.rhs.measures_mut()) {
                    for r in x.refs_mut() {
                        if let Some(local) = named.get(&crate::syntax::ref_text(r)) {
                            *r = Ref { span: r.span, ..Ref::new(local) };
                        }
                    }
                }
            }
            StmtKind::Relation(r) => {
                if let Some(w) = r.form.written_mut() {
                    let local = named.values().next().expect("one set").clone();
                    // the member, read here once: the elaborator matches it, not the word (#188)
                    let at = w.ops[1].span;
                    let path = vec![Seg::Member(member.expect("an edge's member"))];
                    w.ops[1] = Ref { root: Name { text: local, span: at }, path, span: at };
                }
            }
            _ => {}
        }
        out.push((st, path.to_vec(), sc.clone()));
        Some(out)
    }

    /// Whether `st` states a term of a solid's set: it reads the solid's point, or one a
    /// measurement there reads another set at.
    pub(super) fn in_solid(&self, st: &Stmt, sc: &Scope, alias: &dyn super::resolve::Aliases) -> bool {
        let reads = |r: &Ref| self.look(alias).raw(r, sc).is_some_and(|(abs, rest)| {
            rest.is_empty() && (self.sets.of_solids.contains(&abs) || self.sets.measured.contains(&abs))
        });
        match &st.kind {
            StmtKind::Relation(r) => r.form.written().is_some_and(|w| w.ops.iter().any(reads)),
            StmtKind::Measured(m) => m.lhs.measures().into_iter().chain(m.rhs.measures())
                .flat_map(|x| x.refs()).any(reads),
            _ => false,
        }
    }

    /// **A set's surface** (#183): the set made beside `abs` whose body is `abs`'s with each bound
    /// made the equality at its number (`Written::equality`) — a ball's sphere, a half-space's
    /// plane, a side's surface, a grown side's the offset one — by its absolute name
    /// (`{abs}#surface`), made once.  An interval's two surfaces are no one surface: kept.
    fn surface_of(&mut self, abs: &str, alias: &BTreeMap<String, String>) -> String {
        let key = keys::surface(abs);
        if !self.sets.made.contains_key(&key) {
            let site = &self.sets.made[abs];
            let mut lit = site.lit.clone();
            // a plain distance from a region in it is the ordinary one (#783), said before its
            // bound is made the equality the surface is at
            for st in lit.body.iter_mut() {
                let StmtKind::Relation(r) = &mut st.kind else { continue };
                if let Some(w) = r.form.written_mut() {
                    self.ordinary_distance(w, &site.scope, alias);
                    w.equality();
                }
            }
            let made = Site::of(lit, site.scope.clone(), site.within);
            self.sets.made.insert(key.clone(), made);
            self.names.insert(key.clone());
        }
        key
    }

    /// A use as `expand_set_uses` found it (`set_use`), described as it was written: the word,
    /// the operands that are no set, and the sets as written — its parentheses each case's own.
    fn set_use_of<'u>(
        &self,
        st: &'u Stmt,
        rel: &'u Relation,
        path: &'u [PathStep],
        sc: &'u Scope,
        found: Vec<(usize, String)>,
    ) -> SetUse<'u> {
        let w = rel.form.written().expect("a set's use is written");
        let worded = Worded {
            word: w.spelled(),
            ops: (0..w.ops.len())
                .filter(|i| found.iter().all(|(k, _)| k != i))
                .map(|i| w.ops[i].clone())
                .collect(),
            args: String::new(),
            sets: found.iter().map(|(k, _)| (*k, self.set_written(&w.ops[*k]))).collect(),
            through: Vec::new(),
            laid: None,
            span: w.word.span,
        };
        SetUse { u: Use { st, rel, path, scope: sc, at: w.word.span }, w, found, worded }
    }

    /// A use of a set at a solid's point, noted as what the solid is made of
    /// (`SetState::made_with`).
    fn note_made_of(&mut self, su: &SetUse, alias: &BTreeMap<String, String>) {
        let [(k, set)] = su.found.as_slice() else { return };
        let Some(point) = su.w.ops.get(1 - *k).filter(|_| set.contains('.')) else { return };
        let Some((point, rest)) = self.look(alias).raw(point, su.u.scope) else { return };
        if rest.is_empty() && self.sets.of_solids.contains(&point) {
            self.sets.made_with(set, &point);
        }
    }

    /// Whether a use cannot place the point it reads its sets' bodies at (`placed`) — a claim,
    /// a body walked for its derivative, or a body making geometry of its own only the point on
    /// it would place — said, once, where the word is.
    fn refused(&mut self, su: &SetUse, placed: Placed) -> bool {
        let beside = su.found.iter().find_map(|(_, abs)| self.sets.made[abs].shape.beside.clone());
        let m = su.refuse_derivative(&placed).or_else(|| beside.map(|set| format!(
            "a point on `{set}` is read at a place of its own the solve finds, and nothing is \
             read along the face there yet, a tangency or a distance: put points on it, or draw \
             on a flat face"
        ))).or_else(|| {
            su.found.iter().find_map(|(k, abs)| {
                let what = self.sets.made[abs].shape.makes.as_deref()?;
                placed.made(&ref_text(&su.w.ops[*k]), what)
            })
        });
        let Some(m) = m else { return false };
        self.once(Code::E040, su.u.at, m);
        true
    }

    /// One use of one set, `q coincident S`, `q inside S` or `l tangent S` (§6.21).
    fn expand_use(&mut self, su: &SetUse, alias: &BTreeMap<String, String>) {
        let (k, abs) = su.set();
        let (w, at) = (su.w, su.u.at);
        let word = w.word.text.as_str();
        let name = public_path(abs);
        // a side, said as a bound (`Written::lower_side`): the body with its number bounded
        let mut lowered = w.clone();
        lowered.lower_side();
        let side = match lowered.args.as_slice() {
            [] => None,
            [crate::syntax::OpArg::Bound { cmp, hi: None, grow: None, .. }]
                if lowered.word.text == "coincident" => Some(*cmp),
            _ => {
                let m = if w.bound_by().is_some_and(|by| by != crate::syntax::Binds::Set) {
                    format!("what holds of a curve's points is read as a bound written there, and \
                             not yet as being in a set: write what `{name}` says, `q distance(<= \
                             2mm) l`")
                } else {
                    format!("`{word}` with a set takes nothing in its parentheses")
                };
                self.once(Code::E040, at, m);
                return;
            }
        };
        let tangent = word == "tangent";
        if tangent && self.refused(su, Placed::Contact { word, name: &name }) {
            return;
        }
        let site = self.sets.made[abs].clone();
        let mut body = site.lit.body;
        // a drawn point in a set that states an equality beside its bounds — a curve and where on
        // it, an arc — is in it as written ([0.205]); inside it is no side of the equality
        let equality = |st: &Stmt| {
            written_of(st).is_some_and(|w| w.dim().is_some() && w.bound().is_none())
        };
        // — and a solid's point is put in one the same way (#1954), its equality refused as the
        // surface it is (`regions::bounds_nothing`)
        let as_written = side == Some(Cmp::Le) && w.lowered == crate::syntax::Lowered::Set
            && body.len() > 1 && body.iter().any(equality);
        if side != Some(Cmp::Ge) && body.iter().any(equality) {
            let probe = self.solids_point(&w.ops[1 - k], su.u.scope, alias);
            if let (Some(p), Some(told)) = (probe, self.surface_told(abs)) {
                self.sets.surfaces.insert((p, self.set_written(&w.ops[k])), told);
            }
        }
        // **inside or outside a set** (§9.6): its body with its one number a bound
        if let Some(side) = side.filter(|_| !as_written) {
            if let Err(m) = region_body(&mut body, &site.shape, side, word, at, &name) {
                self.once(Code::E040, at, m);
                return;
            }
        }
        let u = &su.u;
        let mut app = self.begin(u, &site.scope).of_set();
        let other = w.ops[1 - k].clone();
        let bound = site.lit.bound.text;
        // named as the document names it anywhere: its own name, or its boundary's
        let one = keys::of_one_use(abs).map(|f| (f, true));
        let called = match one.unwrap_or_else(|| keys::surface_of(abs)) {
            (of, _) if of.contains('#') => (self.set_written(&w.ops[k]), true),
            (of, true) => (format!("boundary({})", public_path(of)), false),
            (of, false) => (public_path(of), false),
        };
        let beside = body.iter().any(|st| !matches!(st.kind, StmtKind::Relation(_)
            | StmtKind::Param(_) | StmtKind::Group(_) | StmtKind::Decl(_)));
        // a tangency: the body at a contact on the line, then differentiated along it; else the
        // body at the point — differentiated already where the use is in a body being
        // differentiated (a tangency there was refused above)
        let walks = if tangent {
            self.bind_to_use(&app, keys::LINE, other, u);
            self.contact(&app, u.st, &bound, at, u.path);
            let inside = app.scope().clone();
            self.puts_on(&mut app, called, local(&bound, at), &inside, beside);
            let toward = AlongBy::Line(local(keys::LINE, at));
            let key = app.prefix().to_string();
            let made = Some(key.clone());
            vec![Pass::Itself, Pass::Along(Along { point: local(&bound, at), toward, key, made })]
        } else {
            // out of a set is no set of its own
            if side != Some(Cmp::Ge) && !u.rel.claim && u.rel.used.is_none() {
                self.puts_on(&mut app, called, other.clone(), u.scope, beside);
            }
            self.bind_to_use(&app, &bound, other, u);
            vec![self.inherited_twin(&app, u).into()]
        };
        self.apply_set(u, site.within, app, body, &walks, su.worded.clone());
    }

    /// Two sets tangent at a point, `S1 tangent(at: m) S2` (§6.21): their tangent spaces at `m`
    /// are one — every direction along the first there is along the second.  Two directions span
    /// the first's, each solved for in a chart (`model::Toward::Chart`), and each set's body is
    /// stated as its derivative along both at `m`: four rows over two unknowns for two surfaces.
    /// `m` on each is stated beside it (`m coincident S1`); the word walks each body only for
    /// what it makes, so a body with geometry of its own, which the incidence would place, is
    /// refused.
    fn expand_pair(&mut self, su: &SetUse) {
        let (w, at) = (su.w, su.u.at);
        let names: Vec<String> = su.found.iter().map(|(k, _)| ref_text(&w.ops[*k])).collect();
        let spell = |m: &str| format!("`{} tangent(at: {m}) {}`", names[0], names[1]);
        let Some(point) = at_point(w) else {
            let m = format!("two sets touch at a point, which the word names: {}", spell("m"));
            self.once(Code::E040, at, m);
            return;
        };
        if self.refused(su, Placed::Pair(&spell(&ref_text(&point)))) {
            return;
        }
        // one derivative per direction, which both sets' rows share — under the statement as
        // written, so two tangencies of one body take directions apart
        let u = &su.u;
        let id = u.scope.pred.written.unwrap_or(u.st.id).0;
        let charts = [0u8, 1].map(|k| keys::chart(u.scope.prefix(), id, k));
        let worded = Worded { args: format!("at: {}", ref_text(&point)), ..su.worded.clone() };
        for (n, (_, abs)) in su.found.iter().enumerate() {
            let site = self.sets.made[abs].clone();
            let app = self.begin_nth(u, &site.scope, n).of_set();
            let bound = site.lit.bound.text;
            self.bind_to_use(&app, &bound, point.clone(), u);
            let along = |k: u8| charted(local(&bound, at), k, charts[k as usize].clone());
            let walks = [Pass::Made, along(0), along(1)];
            let body = site.lit.body;
            self.apply_set(u, site.within, app, body, &walks, worded.clone());
        }
    }

    /// A plane tangent to a set at a point, `P tangent(at: m) S` (§6.21, #148): `P` is `S`'s
    /// tangent plane at `m` — the body differentiated at `m` along each of `P`'s axes, as two
    /// sets' tangency is along its charts, and `m` on `P` (a row only where the drawing does not
    /// draw it there, `program::relations`).  `m` on `S` is stated beside it, as for two sets.
    /// What the body already says along the plane — a cone's along its generator, where the
    /// apex is on `P` — makes the two derivatives dependent: the system's rank finds that
    /// (`diagnose`), and nothing here knows a shape.
    fn expand_touch(&mut self, su: &SetUse) {
        let (k, abs) = su.set();
        let (w, at) = (su.w, su.u.at);
        let set = self.set_written(&w.ops[k]);
        let spell = |m: &str| format!("`P tangent(at: {m}) {set}`");
        let Some(point) = at_point(w) else {
            let m = format!("a plane touches a set at a point, which the word names: {}",
                spell("m"));
            self.once(Code::E040, at, m);
            return;
        };
        if self.refused(su, Placed::Touch { spelled: &spell(&ref_text(&point)), set: &set }) {
            return;
        }
        let plane = w.ops[1 - k].clone();
        let worded = Worded { args: format!("at: {}", ref_text(&point)), ..su.worded.clone() };
        let u = &su.u;
        let site = self.sets.made[abs].clone();
        let app = self.begin(u, &site.scope).of_set();
        let bound = site.lit.bound.text;
        self.bind_to_use(&app, &bound, point.clone(), u);
        // the plane's own two directions, each a derivative of its own, under the statement as
        // written
        let id = u.scope.pred.written.unwrap_or(u.st.id).0;
        let mut walks = vec![Pass::Made];
        for (n, axis) in ["u", "v"].into_iter().enumerate() {
            let mut r = plane.clone();
            r.path.push(Seg::Field(Name { text: axis.to_string(), span: at }));
            let name = keys::plane_axis(axis);
            self.bind_to_use(&app, &name, r, u);
            walks.push(Pass::Along(Along {
                point: local(&bound, at),
                toward: AlongBy::Line(local(&name, at)),
                key: keys::plane_along(u.scope.prefix(), id, n),
                made: None,
            }));
        }
        self.apply_set(u, site.within, app, site.lit.body, &walks, worded.clone());
        // and the point on the plane
        let mut on = relation(("coincident", at), Infix, vec![point, plane], Vec::new(), u.st.span);
        // (said as the statement it is of, where that lays a curve on a face: #1394)
        on.word = Some(match &su.u.rel.word {
            Some(w) if w.laid.is_some() => w.clone(),
            _ => worded,
        });
        let kind = StmtKind::Relation(on);
        let made = Stmt { id: u.st.id, kind, span: u.st.span, chained: Chained::No };
        self.out.push((made, u.path.to_vec(), u.scope.clone()));
    }

    /// The set a set is one side of (`BodyShape::side_of`), by absolute name, and whether it is
    /// the outside — `None` for any other.
    fn side_of_set(&mut self, abs: &str, alias: &BTreeMap<String, String>, path: &[PathStep])
        -> Option<(String, bool)> {
        let site = self.sets.made.get(abs)?;
        let (other, outside) = site.shape.side_of.clone()?;
        if let Some(made) = self.in_place(abs, &other, path) {
            return Some((made, outside));
        }
        let site = &self.sets.made[abs];
        let (abs, rest) = self.look(alias).raw(&other, &site.scope)?;
        (rest.is_empty() && self.sets.made.contains_key(&abs)).then_some((abs, outside))
    }

    /// The set `r` names where it is one **written in place in the body of the set `abs`** (#1920), a set or
    /// a call of a family of them, made beside it, once: what a body names is made where the body is
    /// walked, at a use (`path`), and this one is read before any.  Only one that reads neither the point
    /// the body binds nor what else it makes is the same set at every use, and so the set a name for it
    /// would be.
    fn in_place(&mut self, abs: &str, r: &Ref, path: &[PathStep]) -> Option<String> {
        let site = self.sets.made.get(abs)?.clone();
        let named = |st: &&Stmt| matches!(st.chained, Chained::InPlace(_)) && r.path.is_empty()
            && st.kind.bound_name().is_some_and(|n| n.text == r.root.text);
        let body = &site.lit.body;
        let st = body.iter().find(named)?;
        // one holding a set or a face in its own arguments is made of more than its own text
        let holds = body.iter().any(|x| x.chained == Chained::InPlace(st.id));
        let mut own: BTreeSet<&str> = [site.lit.bound.text.as_str()].into();
        own.extend(body.iter().filter_map(|st| st.kind.bound_name()).map(|n| n.text.as_str()));
        match &st.kind {
            StmtKind::Set(s) => {
                let key = keys::in_place(abs, &r.root.text);
                if !self.sets.made.contains_key(&key) {
                    if self.reads_any(&s.lit, &own) {
                        return None;
                    }
                    let mut made = Site::new(s.lit.clone(), site.scope.clone());
                    made.within = site.within;
                    self.sets.made.insert(key.clone(), made);
                    self.names.insert(key.clone());
                }
                Some(key)
            }
            StmtKind::Instance(inst) if !holds => {
                let key = format!("{}{}", site.scope.prefix(), inst.name.text);
                if !self.sets.made.contains_key(&key) {
                    if self.says_any(st.span, &[], &own) {
                        return None;
                    }
                    let mut vals = (*site.scope.vals).clone();
                    if self.without_end(site.within, st.span) {
                        return None;
                    }
                    let using = std::mem::replace(&mut self.sets.using, site.within);
                    self.body(std::slice::from_ref(st), &site.scope, &mut vals, path, 1);
                    self.sets.using = using;
                }
                self.sets.made.contains_key(&key).then_some(key)
            }
            _ => None,
        }
    }

    /// Whether the set `lit`, as the document writes it, reads any of `names`, a name it binds itself its
    /// own.
    fn reads_any(&self, lit: &SetLit, names: &BTreeSet<&str>) -> bool {
        let names: BTreeSet<&str> = names.iter().copied().filter(|n| *n != lit.bound.text).collect();
        let nested: Vec<&SetLit> = lit.body.iter().filter_map(|st| match &st.kind {
            StmtKind::Set(s) => Some(&s.lit),
            _ => None,
        }).collect();
        let spans: Vec<Span> = nested.iter().map(|n| n.span).collect();
        self.says_any(lit.span, &spans, &names) || nested.into_iter().any(|n| self.reads_any(n, &names))
    }

    /// Whether the text at `at` says any of `names` outside `but` — taken to where there is no text.
    fn says_any(&self, at: Span, but: &[Span], names: &BTreeSet<&str>) -> bool {
        let Some(text) = self.prog.span_text(at) else { return true };
        let within = |i: usize| but.iter().any(|n| (n.lo as usize..n.hi as usize).contains(&i));
        // (`.r` is a member and `r:` in a call's parentheses a label, and neither reads the name)
        let mut word = String::new();
        let (mut before, mut last) = (' ', ' ');
        let mut i = at.lo as usize;
        for (k, c) in text.char_indices().chain([(text.len(), ' ')]) {
            if (c.is_alphanumeric() || c == '_') && !within(i) {
                if word.is_empty() {
                    before = last;
                }
                word.push(c);
            } else {
                let label = matches!(before, '(' | ',') && text[k..].trim_start().starts_with(':');
                if before != '.' && !label && names.contains(word.as_str()) {
                    return true;
                }
                word.clear();
            }
            if !c.is_whitespace() {
                last = c;
            }
            i += c.len_utf8();
        }
        false
    }

    /// **A point's distance from a set, and a side of a set grown** (§6.21, F4): `p distance(d,
    /// side: outside) S` is `p` the signed distance `d` from `S`'s surface, positive on its
    /// outside, where its measure exceeds its number; `p distance(<= d, side: outside) S` is
    /// within `S` grown by `d` and `side: inside` within its outside grown by `d` — a bound on
    /// that signed distance (`inside(d)` is retired, #266).
    /// One meaning, said three ways, by what `S`'s body measures and where `p` is:
    ///
    /// * a **distance** (a sphere, a cylinder, a level): the signed distance is the measure less
    ///   its number, so the offset moves the number — `p distance(r + d) c` — anywhere;
    /// * another measure (a cone's angle) at a **region solid's probe**: the bound carries the
    ///   offset (`OpArg::Bound::grow`), a term of the solid that is the cone's exact offset;
    /// * a drawn point: a **foot** on `S`, declared at the body's point and walked as the body,
    ///   `p` at `d` from it on the side named, and `p − foot` square to `S` there — the body
    ///   and the distance each differentiated along two directions solved for at the foot
    ///   (charts, as two sets touching are), which is `S` tangent there to the sphere about `p`.
    ///
    /// This reads the reach off its set (`reach_across` where the set is one side of another)
    /// and applies it by `reach_number` or `reach_foot`.
    fn expand_reach(&mut self, su: &SetUse, alias: &BTreeMap<String, String>) {
        use crate::syntax::OpArg;
        let (k, abs) = su.set();
        let (w, rel, at) = (su.w, su.u.rel, su.u.at);
        let word = w.word.text.as_str();
        let set = self.set_written(&w.ops[k]);
        // `side:` on a set with an inside, written so, is the retired spelling (#783): the
        // ordinary distance needs none; a sheet's two sides are another meaning, and stay
        let side = w.sel("side").filter(|_| word == "distance" && !w.lowered.any());
        if let Some(side) = side.filter(|_| self.sheet_rails(&self.sets.made[abs], alias).is_none())
        {
            let m = if side == "inside" {
                format!("`side: inside` is retired (#783): the distance from what is not in \
                    `{set}` is `p distance(d) {{ q | q not in {set} }}`")
            } else {
                format!("`side: outside` is retired (#783): the distance from a set is nothing \
                    inside it, so `p distance(d) {set}` is already outside it")
            };
            return self.once(Code::E040, w.key_span("side").unwrap_or(at), m);
        }
        // a side grown, as a set's body carries it (`Written::lower_side`): a bounded distance
        let mut lowered = w.clone();
        lowered.lower_side();
        if lowered.word.text != "distance" {
            let m = format!("`{word}` grows `{set}` by one distance: `{word}(d) {set}`");
            return self.once(Code::E040, at, m);
        }
        let errors = self.sets.errors;
        if let Some((other, lowered)) = self.reach_across(abs, &lowered, su.u.path, alias) {
            let rel = Relation { form: RelationForm::Written(lowered), ..su.u.rel.clone() };
            let across = self.set_use_of(su.u.st, &rel, su.u.path, su.u.scope, vec![(k, other)]);
            return self.expand_reach(&across, alias);
        }
        // what it is a side of was made here, and refused: a family that calls itself without
        // end is that, and not a set with no surface (#1952)
        if self.sets.errors > errors {
            return;
        }
        // a recognised sheet (#645): built exactly as a band, never applied as a body
        if let Some(rails) = self.sheet_rails(&self.sets.made[abs], alias) {
            return self.reach_sheet(su, &lowered, rails, abs, alias);
        }
        let Reach { cmp, text, grows, args, through } = match reach_of(&lowered, &set) {
            Ok(r) => r,
            Err(m) => return self.once(Code::E040, at, m),
        };
        // described as written: a side grown by its distance
        let args = if word == "distance" { args } else { text.clone() };
        // a region of one bound has the surface the bound's number makes (#183): measured from,
        // its outside the bound's (the larger side of `<=`, the smaller of `>=`)
        let mut grows = grows;
        let mut flipped = false;
        let mut surface: Option<SetLit> = None;
        let site = &self.sets.made[abs];
        if site.shape.region {
            match one_bound(site) {
                Some((bare, ge)) => {
                    grows ^= ge;
                    flipped = ge;
                    surface = Some(bare);
                }
                None => {
                    let m = format!("`{set}` is a region, with no surface to measure from: \
                                     measure from the set it is bounded by");
                    return self.once(Code::E040, at, m);
                }
            }
        }
        let lit = surface.as_ref().unwrap_or(&site.lit);
        let cmp = if flipped { cmp.and_then(|c| c.turned()) } else { cmp };
        // the one relation of its point, holding the number its surface is at (a surface's is the
        // region's one)
        let [i] = site.shape.relations[..] else {
            let m = format!("a distance is measured from a surface, and `{set}` says {} things of \
                             its point",
                site.shape.relations.len());
            return self.once(Code::E040, at, m);
        };
        if !written_of(&lit.body[i]).is_some_and(|w| w.dim().is_some()) {
            let m = format!("`{set}` holds no number its surface is at, to measure from");
            return self.once(Code::E040, at, m);
        }
        // the distance, read where the use is — a length, which a bare number is taken as where
        // one is wanted (§3.3) — and signed toward the outside; a text the use's scope wrote over
        // an unknown reads it as declared
        let length = |text: &str| match value_read(text, &*su.u.scope.vals, &self.unknowns, self.units) {
            Ok(d) if d.dim.fits(crate::units::Dim::LENGTH) =>
                d.taken(crate::units::Dim::LENGTH, "distance").map_err(|e| format!("`{text}`: {e}")),
            Ok(_) => Err(format!("`{text}` is a distance from `{set}`, a length")),
            Err(e) => Err(format!("`{text}`: {e}")),
        };
        let read = through.iter().map(|t| length(t)).collect::<Result<Vec<_>, String>>();
        let (d, through) = match length(&text).and_then(|d| Ok((d, read?))) {
            Ok(read) => read,
            Err(m) => return self.once(Code::E103, at, m),
        };
        let distance = written_of(&lit.body[i]).is_some_and(|m| m.word.text == "distance");
        let probe = self.look(alias).raw(&w.ops[1 - k], su.u.scope)
            .is_some_and(|(p, rest)| rest.is_empty() && self.sets.probes.contains(&p));
        // a drawn point's foot is on the set, moved by one distance: where the offsets it is taken
        // through are known to be one (#1920)
        if !distance && !probe && !through.is_empty() {
            let bulk = written_of(&lit.body[i]).filter(|m| m.word.text == "angle").and_then(|m| m.dim())
                .and_then(|(t, _)| value_aff(t, &*site.scope.vals, self.units).ok()?.number())
                .and_then(|a| offsets::cone(expr::to_arg_units(crate::constraints::SpecKind::Angle, a)))
                .unwrap_or(Bulk::Neither);
            let sign = if grows { 1.0 } else { -1.0 };
            let totals: Vec<TermNumber> = through.iter().chain([&d]).map(|t| TermNumber {
                c: t.c * sign,
                free: t.free.clone().filter(|_| t.m != 0.0).map(|x| (x, t.m * sign)),
            }).collect();
            if offsets::first(&totals, bulk).is_none_or(|n| n != TermNumber::stated(0.0)) {
                return self.once(Code::E040, at, offsets::not_one(&set));
            }
        }
        // a distance a number comes to nothing (`std.sets.Offset(S, d: 0mm)`, an allowance of
        // none): a bound on it is the set's own side, and a point at it is on the set, as
        // `coincident` says; a zero written so, not by a set's application, is said so
        let written = !rel.space && w.args.iter().any(|a| {
            matches!(a, OpArg::Dim(t, _) if expr::is_literal(&expr::unhomed(t)))
        });
        let through = if distance || probe { through } else { Vec::new() };
        if d.number() == Some(0.0) && word == "distance" && cmp.is_none() && through.is_empty() {
            if !written {
                let mut on = w.clone();
                on.word.text = "coincident".to_string();
                on.args.clear();
                // on a region's boundary, its bound made the equality (#783)
                let mut found = su.found.clone();
                if surface.is_some() {
                    let owned = abs.to_string();
                    let key = self.surface_of(&owned, alias);
                    found = vec![(k, key)];
                }
                let rel = Relation { form: RelationForm::Written(on), ..rel.clone() };
                let on = self.set_use_of(su.u.st, &rel, su.u.path, su.u.scope, found);
                return self.expand_use(&on, alias);
            }
            let m = format!("a point at no distance from `{set}` is on its boundary: `p in \
                boundary({set})`");
            return self.once(Code::E040, at, m);
        }
        let reached = Reached {
            lit: lit.clone(),
            i,
            cmp,
            text,
            d,
            through,
            grows,
            closure: site.scope.clone(),
            within: site.within,
            worded: Worded { args, ..su.worded.clone() },
            set,
        };
        if distance || probe {
            self.reach_number(su, reached, distance)
        } else {
            self.reach_foot(su, reached)
        }
    }

    /// A distance from one side of another set, `{ q | q outside S }` or `{ q | q inside S }`
    /// (#209): from `S`'s surface, the sides turned round from its outside and as they are from
    /// its inside — and where `S` is one side of another in turn, from that one's, to the set that
    /// is none, in a loop and not a call apiece (#1951).  That set and the use of it, from
    /// `lowered`, the use its side said as a bound; `None` where `abs` is no side of another.
    fn reach_across(
        &mut self,
        abs: &str,
        lowered: &Written,
        path: &[PathStep],
        alias: &BTreeMap<String, String>,
    ) -> Option<(String, Written)> {
        let (mut of, mut turned) = self.side_of_set(abs, alias, path)?;
        while let Some((other, outside)) = self.side_of_set(&of, alias, path) {
            of = other;
            turned ^= outside;
        }
        let mut lowered = lowered.clone();
        if turned {
            lowered.turn_side();
        }
        Some((of, lowered))
    }

    /// A reach whose set's number is a **distance**, moved by the offset, or whose point is a
    /// region solid's **probe**, the bound on the set's number carrying it (`OpArg::Bound::grow`).
    fn reach_number(&mut self, su: &SetUse, reached: Reached, distance: bool) {
        use crate::syntax::OpArg;
        let Reached { mut lit, i, cmp, text, d, through, grows, closure, within, worded, set } = reached;
        let at = su.u.at;
        // the number moved, or the bound on the number offset
        if !distance && cmp.is_none() {
            let m = format!("a region solid's point is bounded: `p distance(<= {text}) {set}`");
            return self.once(Code::E040, at, m);
        }
        let StmtKind::Relation(r) = &mut lit.body[i].kind else { unreachable!("a relation") };
        let measured = r.form.written_mut().expect("a number is written");
        let signed = |d: Aff| if grows { d } else { d.times(-1.0) };
        let mut grow = signed(d);
        // what the number came to after each offset but this last (#1920): a cone's of its surface, a
        // distance's of what it is measured from, its own number the first
        let mut after = measured.through().to_vec();
        measured.args.retain(|a| !matches!(a, OpArg::Through(_)));
        let mut given: Vec<(String, Aff)> = Vec::new();
        let through = through.into_iter().map(signed).enumerate();
        if distance {
            let n = measured.dim_index().expect("a number");
            let OpArg::Dim(t, _) = &mut measured.args[n] else { unreachable!("a number") };
            // the number moved, worked out where the set states it: added as numbers, an
            // unknown either reads keeps its dimension, which a text written over it would
            // lose (a free name in a text is a plain number until its slot says otherwise)
            let own = value_aff(t, &*closure.vals, self.units).ok()
                .and_then(|a| a.taken(crate::units::Dim::LENGTH, "distance").ok());
            let moved = |key: String, by: Aff| {
                let sum = own.as_ref().and_then(|a| a.plus(&by, 1.0).ok());
                let text = if sum.is_some() { key.clone() } else { format!("({t}) + {key}") };
                (text, key, sum.unwrap_or(by))
            };
            after.push((t.clone(), at));
            for (k, by) in through {
                let (text, key, by) = moved(keys::through(k), by);
                after.push((text, at));
                given.push((key, by));
            }
            let (text, _, by) = moved(keys::GROW.to_string(), grow);
            *t = text;
            grow = by;
        } else {
            for (k, by) in through {
                after.push((keys::through(k), at));
                given.push((keys::through(k), by));
            }
        }
        let n = measured.dim_index().expect("a number");
        if let Some(cmp) = cmp {
            let carried = (!distance).then(|| (keys::GROW.to_string(), at));
            measured.args.insert(n, OpArg::Bound { cmp, span: at, hi: None, grow: carried });
        }
        if !after.is_empty() {
            measured.args.push(OpArg::Through(after));
        }
        let u = &su.u;
        let mut app = self.begin(u, &closure).of_set();
        app.give(keys::GROW, grow);
        for (key, by) in given {
            app.give(&key, by);
        }
        let bound = lit.bound.text.clone();
        self.bind_to_use(&app, &bound, su.w.ops[1 - su.set().0].clone(), u);
        let walks = vec![self.inherited_twin(&app, u).into()];
        self.apply_set(u, within, app, lit.body, &walks, worded);
    }

    /// A reach from a drawn point: a **foot** on the set, at the body's point, the point at the
    /// distance from it on the side named and square to the set there.
    fn reach_foot(&mut self, su: &SetUse, reached: Reached) {
        use crate::syntax::OpArg;
        let Reached { mut lit, cmp, d, grows, closure, within, worded, set, .. } = reached;
        let (u, at) = (&su.u, su.u.at);
        // a foot on the set: refused where it cannot be one — a choice of root, a claim, a body
        // walked for its derivative, or one making geometry only the point on it would place
        if cmp.is_some() {
            let m = format!("a bound on a point's distance from `{set}` chooses among roots its \
                             foot does not say: bound a region solid's point, or state the \
                             distance");
            return self.once(Code::E040, at, m);
        }
        if self.refused(su, Placed::Foot(&set)) {
            return;
        }
        let k = su.set().0;
        let mut app = self.begin(u, &closure).of_set();
        app.give(keys::REACH, d);
        self.bind_to_use(&app, keys::POINT, su.w.ops[1 - k].clone(), u);
        self.bind_to_use(&app, keys::SET, su.w.ops[k].clone(), u);
        let bound = lit.bound.text.clone();
        // the foot, at the body's point, where the point is to start
        let seed = crate::syntax::AtRef::at(local(keys::POINT, at));
        self.hidden_point(&app, u.st, &bound, seed, at, u.path);
        // the point at the distance from it, on the side named — and the foot, which stands on
        // the surface, seeded on its other side, so the two start apart the way they end; each
        // a statement of the body of its own, so the uses among them are applied apart
        // (`PredWalk::written`), stamped as the use's once walked
        let span = u.st.span;
        let dim = OpArg::Dim(keys::REACH.to_string(), at);
        let ops = vec![local(keys::POINT, at), local(&bound, at)];
        let (side, other) = if grows { ("outside", "inside") } else { ("inside", "outside") };
        let set = local(keys::SET, at);
        let made = [
            relation(("distance", at), Infix, ops, vec![dim], span),
            relation((side, at), Infix, vec![local(keys::POINT, at), set.clone()], vec![], span),
            relation((other, at), Infix, vec![local(&bound, at), set], Vec::new(), span),
        ];
        for (n, r) in made.into_iter().enumerate() {
            let id = crate::syntax::StmtId(FOOT_STATEMENTS - n as u32);
            let kind = StmtKind::Relation(r);
            lit.body.push(Stmt { id, kind, span, chained: Chained::No });
        }
        // the body at the foot, then it and the distance along two directions there
        let along = |k: u8| charted(local(&bound, at), k, keys::foot_chart(app.prefix(), k));
        let walks = [Pass::Itself, along(0), along(1)];
        self.apply_set(u, within, app, lit.body, &walks, worded);
    }

    /// A set as the statement wrote it: its name, or — written in place — its text, on one line.
    pub(super) fn set_written(&self, r: &Ref) -> String {
        match self.prog.span_text(r.span).filter(|_| r.root.text.starts_with('#')) {
            Some(text) => text.split_whitespace().collect::<Vec<_>>().join(" "),
            None => ref_text(r),
        }
    }

    /// `l tangent S`'s contact: a point standing in space, on the line, seeded at its middle
    /// (`program::set_uses::start_contacts` starts it on the set, where the set runs along the line) —
    /// declared at the bound name under the use's prefix, so the body reads it as its point.
    fn contact(&mut self, app: &Application, st: &Stmt, bound: &str, at: Span, path: &[PathStep]) {
        let line = local(keys::LINE, at);
        let end = |e: &str| {
            let mut r = line.clone();
            r.path.push(Seg::Field(Name { text: e.to_string(), span: at }));
            r
        };
        let seed_at = crate::syntax::AtRef {
            toward: Some(end("p2")),
            by: Some(("0.5".to_string(), at)),
            ..crate::syntax::AtRef::at(end("p1"))
        };
        self.hidden_point(app, st, bound, seed_at, at, path);
        let ops = vec![local(bound, at), line];
        let on = relation(("coincident", at), Infix, ops, Vec::new(), st.span);
        let kind = StmtKind::Relation(on);
        let made = Stmt { id: st.id, kind, span: st.span, chained: Chained::No };
        self.out.push((made, path.to_vec(), app.scope().clone()));
    }

    /// A point standing in space at the bound name under the use's prefix — a tangency's contact,
    /// a distance's foot — so the body reads it as its point, seeded at `seed`.
    fn hidden_point(
        &mut self,
        app: &Application,
        st: &Stmt,
        bound: &str,
        seed: crate::syntax::AtRef,
        at: Span,
        path: &[PathStep],
    ) {
        let abs = format!("{}{bound}", app.prefix());
        self.names.insert(abs.clone());
        let key = Name { text: abs, span: Span::at(at.lo as usize) };
        let decl = Decl::point(DeclName::Key(key), [0.0; 2], Some(seed));
        let kind = StmtKind::Decl(decl);
        let made = Stmt { id: st.id, kind, span: st.span, chained: Chained::No };
        self.out.push((made, path.to_vec(), app.scope().clone()));
    }
}

/// What in a set's body is geometry of its own — a declaration naming no points it was given,
/// or anything that makes some — which a tangency at a point cannot place; `None` where the body
/// only relates the bound point and what the set was given (a line between two of them is no
/// geometry of its own: it moves as its ends do).
fn makes_points(lit: &SetLit) -> Option<String> {
    for st in &lit.body {
        match &st.kind {
            StmtKind::Relation(_) | StmtKind::Param(_) | StmtKind::Group(_) => {}
            StmtKind::Decl(d)
                if d.kind == crate::model::EntKind::Line
                    && d.children.iter().all(|g| !g.is_empty() && g.iter().all(|k| matches!(k, Kid::Ref(_)))) => {}
            StmtKind::Decl(d) => return Some(d.name.key().text.clone()),
            other => return Some(other.bound_name().map_or_else(|| "a statement".into(), |n| n.text.clone())),
        }
    }
    None
}

/// A relation a set's use states, written as the source would: its word and where the word is
/// said, its fixity, operands and parentheses, and the statement's span.
pub(super) fn relation(
    (word, at): (&str, Span),
    fixity: crate::constraints::Fixity,
    ops: Vec<Ref>,
    args: Vec<crate::syntax::OpArg>,
    span: Span,
) -> Relation {
    let word = Name { text: word.to_string(), span: at };
    Relation::of(RelationForm::Written(crate::syntax::Written {
        word, fixity, ops, args, span, rates: Vec::new(), lowered: crate::syntax::Lowered::No }))
}

/// The point a tangency names, `tangent(at: m)` — `None` where its parentheses hold anything else.
fn at_point(w: &crate::syntax::Written) -> Option<Ref> {
    match w.args.as_slice() {
        [crate::syntax::OpArg::Named(n, v)] if n.text == "at" => match v {
            crate::syntax::Arg::Ref(r) => Some(r.clone()),
            crate::syntax::Arg::Word(x) => Some(local(x.clone(), n.span)),
            _ => None,
        },
        _ => None,
    }
}

/// Whether a written relation is one a set may be used by: `coincident`, `tangent`, `inside` or
/// `outside` between two operands, or a distance from one (`reaches`).
pub(super) fn may_use(w: &crate::syntax::Written) -> bool {
    w.ops.len() == 2
        && (matches!(w.word.text.as_str(), "coincident" | "tangent" | "inside" | "outside")
            || reaches(w))
}

/// Whether a written relation measures from a set's surface (F4): a distance with a side only a
/// surface has (`side: outside`) — so a plain distance never enters the walk of a set's uses.
fn reaches(w: &crate::syntax::Written) -> bool {
    w.word.text == "distance" && matches!(w.sel("side").as_deref(), Some("outside" | "inside"))
}

/// The set a set is one side of, as its body writes it, and whether it is the outside: `{ q | q
/// outside S }` (its body one bounded use of `S`, no number of its own) — `None` for any other.
fn side_of(lit: &SetLit) -> Option<(Ref, bool)> {
    // (a set or a call written in place in it is a statement beside it, made by `Walk::in_place`)
    let mut said = lit.body.iter().filter(|st| !(matches!(st.chained, Chained::InPlace(_))
        && matches!(st.kind, StmtKind::Set(_) | StmtKind::Instance(_))));
    let (Some(st), None) = (said.next(), said.next()) else { return None };
    let w = written_of(st)?;
    if !may_use(w) || w.dim().is_some() {
        return None;
    }
    let (cmp, _) = w.bound()?;
    let bound = &lit.bound.text;
    let other = match (&w.ops[0], &w.ops[1]) {
        (q, s) | (s, q) if q.path.is_empty() && q.root.text == *bound => s,
        _ => return None,
    };
    Some((other.clone(), cmp == Cmp::Ge))
}

/// **A family's body, split by its point** (§6.21, F3): what reads the bound point — through
/// the declarations that read it — is the set, and what reads none of it is the instance's,
/// made once where the instance is rather than at each use (`std.sets.ConeThrough`'s apex, placed
/// by the point it is given).  Only declarations and written relations are judged; anything else
/// stays with the set.  Each part keeps the order written.
pub(super) fn instance_part(lit: &SetLit) -> (Vec<Stmt>, SetLit) {
    use crate::syntax::{Arg, OpArg};
    // the names a statement reads, by their roots, and the name it defines — `None` for one
    // the split does not judge
    fn reads(st: &Stmt) -> Option<(Vec<&str>, Option<&str>)> {
        match &st.kind {
            StmtKind::Decl(d) if d.computed.is_none() && d.curve.is_none() => {
                let mut out: Vec<&str> = Vec::new();
                for kid in d.children.iter().flatten() {
                    match kid {
                        Kid::Ref(r) => out.push(&r.root.text),
                        Kid::Hint(ks) => {
                            out.extend(ks.dir.iter().flat_map(|d| d.refs()).map(|r| r.root.text.as_str()));
                        }
                        _ => return None,
                    }
                }
                if let Some(at) = &d.seed_at {
                    out.extend([Some(&at.what), at.toward.as_ref(), at.along.as_ref()]
                        .into_iter().flatten().map(|r| r.root.text.as_str()));
                }
                out.extend(d.membership.plane().into_iter().chain(d.membership.also())
                    .map(|r| r.root.text.as_str()));
                Some((out, Some(&d.name.key().text)))
            }
            StmtKind::Relation(r) => {
                let w = r.form.written()?;
                let mut out: Vec<&str> = w.ops.iter().map(|r| r.root.text.as_str()).collect();
                for a in &w.args {
                    match a {
                        OpArg::Ent(r) | OpArg::Named(_, Arg::Ref(r))
                        | OpArg::Slot { arg: Arg::Ref(r), .. } => out.push(&r.root.text),
                        OpArg::Named(_, Arg::Word(x)) => out.push(x),
                        _ => {}
                    }
                }
                Some((out, None))
            }
            _ => None,
        }
    }
    // a point on a ruling between the body's own points (`p coincident(t in (0, 1)) line(m, n)`,
    // #645): where on the ruling is each use's, so the points it joins are each use's, and all
    // that places them — a body with an interval contact of its point is the set's whole
    if super::developable::within_point(lit) {
        return (Vec::new(), lit.clone());
    }
    // some points of sets ([0.212]): the points a `some` binds are each use's, and so are their
    // memberships, which read nothing of the set's point — a body binding any is the set's whole
    let binds = |st: &Stmt| matches!(&st.kind, StmtKind::Relation(r)
        if r.form.written().is_some_and(|w| w.binds()));
    if lit.body.iter().any(binds) {
        return (Vec::new(), lit.clone());
    }
    let judged: Vec<_> = lit.body.iter().map(reads).collect();
    // the names that read the point, grown until no statement adds one
    let mut reading: BTreeSet<&str> = BTreeSet::from([lit.bound.text.as_str()]);
    let mut set = vec![false; lit.body.len()];
    let mut grew = true;
    while grew {
        grew = false;
        for (k, j) in judged.iter().enumerate() {
            let on_point = |(ns, _): &(Vec<&str>, _)| ns.iter().any(|n| reading.contains(n));
            if !set[k] && j.as_ref().is_none_or(on_point) {
                set[k] = true;
                grew = true;
                reading.extend(j.as_ref().and_then(|(_, d)| *d));
            }
        }
    }
    let (body, own): (Vec<_>, Vec<_>) = lit.body.iter().cloned().zip(set).partition(|(_, s)| *s);
    let stmts = |v: Vec<(Stmt, bool)>| v.into_iter().map(|(st, _)| st).collect();
    (stmts(own), SetLit { bound: lit.bound.clone(), body: stmts(body), span: lit.span })
}

/// A statement's written relation, where it is one.
pub(super) fn written_of(st: &Stmt) -> Option<&crate::syntax::Written> {
    match &st.kind {
        StmtKind::Relation(r) => r.form.written(),
        _ => None,
    }
}

/// A set's body as `inside` or `outside` reads it (§6.21, §9.6), rewritten in place: its **one
/// dimension** a bound running `side` (`inside` at most its number, `outside` at least), a
/// region's own bound kept or turned round, and every other statement as written, so a disc is
/// its circle's plane and a bound.  A body stating no number of its own is read as written by
/// `inside`; `outside` turns round its one side of another set (`{ q | q outside toe }`, `{ q |
/// q distance(<= 1mm, side: outside) S }`), and of several is no complement it can say: that is
/// a union, a choice of root.  Every side is a bound here (`lowered`), so turning one is turning
/// its `Cmp`.  `at` is the use's word, where the bound is written; `shape` is the body's, as its
/// site read it.
fn region_body(
    body: &mut [Stmt],
    shape: &BodyShape,
    side: Cmp,
    word: &str,
    at: Span,
    name: &str,
) -> Result<(), String> {
    let measured = |st: &Stmt| matches!(st.kind, StmtKind::Measured(_));
    let dims = &shape.numbers;
    let either = || format!(
        "outside `{name}`'s interval is either side of it: a choice of root, not a region \
         `outside` can say"
    );
    let several = || format!(
        "`{name}` is where several things hold, and what is outside it is where any one fails: a \
         choice of root, not a region `outside` can say"
    );
    // a bound and a turn are two conditions, and outside them either fails (#109); so are a bound
    // of its own and a side of another set, `{ q | q in U; q distance(<= 5mm) b }`, where turning
    // the bound alone would keep `q in U`
    let sided = shape.uses.iter().filter_map(|&i| written_of(&body[i])).any(|w| w.bound().is_some());
    if side == Cmp::Ge && shape.relations.len() > 1 && (shape.turns || sided && dims.len() == 1) {
        return Err(several());
    }
    // and what a block bounds is as many as it runs over
    if shape.blocks && side == Cmp::Ge {
        return Err(several());
    }
    // every number a bound already: `inside` is where all of them hold, as written
    let bounded = |st: &Stmt| measured(st) || written_of(st).is_some_and(|w| w.bound().is_some());
    if dims.len() > 1 && side == Cmp::Le && dims.iter().all(|&i| bounded(&body[i])) {
        return Ok(());
    }
    // the outside of a set of one side of another is that side turned round: outside `{ q | q
    // outside toe }` is inside `toe` (#183, a region's own side as `std.rounds.Chamfered` takes
    // it), outside `{ q | q distance(<= 1mm, side: outside) S }` beyond `S` grown (#192)
    if dims.is_empty() && side == Cmp::Ge {
        if let ([i], 1) = (shape.uses.as_slice(), shape.relations.len()) {
            if let StmtKind::Relation(r) = &mut body[*i].kind {
                if let Some(w) = r.form.written_mut().filter(|w| w.bound().is_some()) {
                    return w.turn_bound().ok_or_else(either);
                }
            }
        }
    }
    let [i] = dims[..] else {
        let uses = !shape.uses.is_empty() || shape.blocks;
        return match (dims.len(), uses, side) {
            (0, true, Cmp::Le) => Ok(()),
            (0, true, _) => Err(several()),
            (0, false, _) => Err(format!("`{name}` states no number for `{word}` to bound")),
            (n, _, _) => Err(format!(
                "`{name}` states {n} numbers, and `{word}` bounds one: say which with a set of one"
            )),
        };
    };
    if let StmtKind::Measured(m) = &mut body[i].kind {
        if side != Cmp::Le {
            m.cmp = m.cmp.map(|c| c.turned().expect("a bound on measurements is one-sided"));
        }
        return Ok(());
    }
    let StmtKind::Relation(r) = &mut body[i].kind else {
        unreachable!("a dimension is a relation")
    };
    let w = r.form.written_mut().expect("a dimension is written");
    if w.bound().is_none() {
        let k = w.dim_index().expect("a dimension's number");
        w.args.insert(k, crate::syntax::OpArg::Bound { cmp: side, span: at, hi: None, grow: None });
        return Ok(());
    }
    // a region already: `inside` keeps its bound, `outside` turns it round
    match side {
        Cmp::Le => Ok(()),
        _ => w.turn_bound().ok_or_else(either),
    }
}

/// A region of one bounded relation as its surface (#183): the body with the bound made the
/// equality (`Written::equality`), and whether the bound ran `>=` (its outside the smaller side).
fn one_bound(site: &Site) -> Option<(SetLit, bool)> {
    let [i] = site.shape.relations[..] else { return None };
    let mut bare = site.lit.clone();
    let StmtKind::Relation(r) = &mut bare.body[i].kind else { return None };
    let w = r.form.written_mut()?;
    let cmp = w.equality()?;
    w.dim().is_some().then_some((bare, cmp == Cmp::Ge))
}

/// **A probe** under `key`: a point standing in space, held at a place no drawing chooses
/// (irrational, off every axis and plane through the origin), so a cone's line from an apex there
/// to it has a length; where it stands decides nothing else — its bounds are terms, never rows.
/// Not `scatter`'s unseeded place: an empty hint span would be written back into the statement
/// that made it.
pub(super) fn probe(key: String, at: Span) -> Decl {
    let mut point = Decl::point(DeclName::Key(Name { text: key, span: at }), [0.0; 2], None);
    point.seed = crate::syntax::PROBE_SEED.to_vec();
    point.seed_text = vec![None; 3];
    point
}

/// The statement ids a distance's foot gives what it adds to the set's body (`expand_reach`), so
/// each is applied under a prefix of its own: past any a program numbers, in a range of their own
/// (`modules::FOOT_STMTS`).
const FOOT_STATEMENTS: u32 = crate::modules::FOOT_STMTS;

/// A set's body walked along the `k`th of two directions solved for at `point` (`Toward::Chart`).
fn charted(point: Ref, k: u8, key: String) -> Pass {
    Pass::Along(Along { point, toward: AlongBy::Chart(k), key, made: None })
}

/// What a distance from a set, or a side of one grown, says (§6.21, F4): the bound on the signed
/// distance from its surface toward its outside (`None` an equation), the distance as written,
/// whether the offset grows the set (toward its outside) or shrinks it, and its parentheses as
/// the culprit reads them.
struct Reach {
    cmp: Option<crate::syntax::Cmp>,
    text: String,
    grows: bool,
    args: String,
    /// What the distance came to after each offset before its last (`OpArg::Through`).
    through: Vec<String>,
}

/// A plain distance from a region read as the ordinary one (#783): from its surface on its
/// outside (`side: outside`), marked lowered so the retired `side:` is not refused in it.
fn outside_side(w: &mut crate::syntax::Written) {
    use crate::syntax::{Arg, Lowered, OpArg};
    let key = Name { text: "side".to_string(), span: Span::at(w.word.span.hi as usize) };
    w.args.push(OpArg::Named(key, Arg::Word("outside".to_string())));
    w.lowered = Lowered::Set;
}

/// `p distance(d, side: outside) S`, `p distance(<= d, side: inside) S`, … — `side:` said,
/// since a surface has two (`reaches`).
fn reach_of(w: &crate::syntax::Written, set: &str) -> Result<Reach, String> {
    use crate::syntax::{Arg, OpArg};
    let (mut cmp, mut text) = (None, None);
    for a in &w.args {
        match a {
            OpArg::Bound { hi: Some(_), .. } => {
                return Err(format!("a distance from `{set}` is bounded on one side of a number"))
            }
            OpArg::Bound { cmp: c, .. } => cmp = Some(*c),
            OpArg::Dim(t, _) => text = Some(t.clone()),
            OpArg::Named(n, Arg::Word(_)) if n.text == "side" => {}
            OpArg::Through(_) => {}
            _ => {
                return Err(format!("a distance from `{set}` takes its number: `p distance(<= d) \
                                    {set}`, or from what is not in it `p distance(<= d) {{ q | q \
                                    not in {set} }}`"))
            }
        }
    }
    let Some(text) = text else { return Err(format!("a distance from `{set}` states a number")) };
    let grows = w.sel("side").as_deref() == Some("outside");
    // a bound on the distance inside is the other way on the distance outside
    let said = cmp.map_or(String::new(), |c| format!("{} ", c.text()));
    let side = if grows { "outside" } else { "inside" };
    Ok(Reach {
        cmp: if grows { cmp } else { cmp.and_then(|c| c.turned()) },
        args: format!("{said}{text}, side: {side}"),
        text,
        grows,
        through: w.through().iter().map(|(t, _)| t.clone()).collect(),
    })
}
