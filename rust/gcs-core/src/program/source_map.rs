//! Statement identities, sketch provenance, and span updates after edits.

use super::{Diag, Severity};
use crate::model::{EntRef, Sketch};
use crate::syntax::{Named, Program, Span, StmtId, StmtKind};
use std::collections::{BTreeMap, BTreeSet};

/// The instances and block copies enclosing a statement, outermost first.
#[derive(Clone, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct InstPath(pub Vec<crate::ir::PathStep>);

/// Where something in the sketch came from.
#[derive(Clone, Debug)]
pub struct Site {
    pub stmt: StmtId,
    pub span: Span,
    pub path: InstPath,
}

/// Provenance for one elaboration. Entity indices and constraint IDs can change
/// on rebuild; retain statement IDs to carry selections across elaborations.
#[derive(Clone, Debug, Default)]
pub struct SourceMap {
    pub(crate) private_names: BTreeMap<String, String>,
    pub of_entity: BTreeMap<EntRef, Site>,
    pub of_constraint: BTreeMap<u32, Site>,
    /// The defined word each constraint's statement was written with (§9.9), where it was one: `a
    /// horizontal b` reaches the sketch as the `Level` its body states, and is described as
    /// written (`io::describe_with`).  The statement's and not the row's, which knows no word.
    words: BTreeMap<u32, WordUse>,
    /// Display names, excluding anonymous resolution keys. `by_name` contains all keys;
    /// `writable` further excludes expanded block copies.
    pub names: BTreeMap<EntRef, Vec<String>>,
    /// Of those, the entities whose name a statement may also be **written** with.  Strictly
    /// narrower than `names`, and a block's copy is the whole of the difference: `#3.0.p` is
    /// what the source calls that copy and carries a `#` no tokenizer will give back.
    writable: BTreeSet<EntRef>,
    by_name: BTreeMap<String, EntRef>,
    made: BTreeMap<StmtId, Vec<Made>>,
    /// The points a `coincident` drew in a plane (§6.7, #105), to the plane: their membership is
    /// that statement's, and no clause of their declarations says it.
    pub(crate) drawn: BTreeMap<usize, usize>,
    /// What reads a motion over a declared parameter in the block of a frame the drawing may move
    /// (#398 E), to that frame and the parameter: seen from the world, it is refused after the
    /// solve where the frame does move (`motions::unseen`).
    pub(crate) unseen: BTreeMap<EntRef, (usize, String)>,
    /// Each twin of a point drawn in several planes (§6.7), to the point: a twin is called by the
    /// point's name, and written by it, since a statement naming the point reads it there.
    pub(crate) twin_of: BTreeMap<EntRef, EntRef>,
    /// Each image a mirrored instance publishes (#578), to its preimage: the image is called by
    /// the name the body gave the preimage, and written by it, since the statement that drew
    /// the one drew the other.
    pub(crate) image_of: BTreeMap<EntRef, EntRef>,
    /// Each entity whose name another now takes (`moved`), to that one: a spline over points in
    /// space, a free curve between them (#138), which a row still reads and is called by it.
    pub(crate) read_as: BTreeMap<EntRef, EntRef>,
    /// Each curve a set draws of its own to say what it is, to the set as the source calls it
    /// (`every q in std.sets.Segment(a, b): …`, #1922): the curve is said by the set's name.
    pub(crate) set_of: BTreeMap<EntRef, String>,
    /// The numbers held by a `fix` the root does not state at its top level — a component's,
    /// `std.Turn` holding the joint of a frame the root declared: said where they are, so a
    /// reconcile never writes them again at the root (`edit::reconcile`'s gauges).
    pub(crate) held_within: BTreeSet<u32>,
    /// Every component instance bound (#452): the path its body's sites start with, the prefix
    /// its names do and which of the program's components it is — what a reader asking what one
    /// instance made, and of which definition, reads (`boundary`).
    pub instances: Vec<Instanced>,
    /// Every name that is another's (#904 B9), absolute to absolute: a group's member naming
    /// geometry or a group (`ends := {foot: a}`), a formal and what the call gave it
    /// (`flatten::Expansion::aliases`).  Read by what a reader asks by name (`read_through`).
    pub(crate) called: BTreeMap<String, String>,
    /// Whether the pass read no solid's faces though a block runs over some, the drawing not
    /// solved yet (`program::at_solve::stands`): not the document's elaboration, but what its next
    /// pass stands on.
    pub(crate) unfaced: bool,
    /// Every pair of faces a set's `… meets …` read apart where the drawing is seeded (#625), to
    /// be read again where it is solved (`program::meets`).
    pub(crate) apart: Vec<crate::flatten::Apart>,
    /// The solids whose flush faces a condition read as one, to be read again where they solve (#1930).
    pub(crate) flush: Vec<crate::flatten::FlushRead>,
    /// Every block over a solid's faces that copied only the faces meeting one (#994), with the
    /// pairs it read apart: read with `apart`, pair by pair (`read_apart`).
    pub(crate) pruned: Vec<crate::flatten::Pruned>,
    /// Every statement whose blocks over a solid's faces may have selected no edge (#962), to be
    /// read edge by edge where the drawing is solved (`program::at_solve::unmade`, W120).
    pub(crate) unmade: Vec<crate::flatten::Unmade>,
    /// Every set of faces that read faces along a direction where the drawing is seeded (#763), to be
    /// decided again where it is solved (`program::meets`).
    pub(crate) along: Vec<crate::flatten::SetRead>,
    /// The faces each `every b in S` of those ranged over (#993).
    pub(crate) every: Vec<crate::flatten::every::List>,
    /// Every set of faces that could not read a solid's faces where the drawing is seeded (#948), by
    /// where its E103 is said, to be read again where it is solved (`program::at_solve`).
    pub(crate) unread: std::collections::BTreeSet<crate::syntax::Span>,
    /// The blocks whose count measures the solved drawing (`flatten::Counted`, #1056): read by the
    /// elaboration alone.
    pub(crate) counted: Vec<crate::flatten::Counted>,
    /// Every statement whose `a meets b` read a solid not built where the drawing stands
    /// (#994): not built, as built on that body (`program::refused::solids`).
    pub(crate) unbuilt: Vec<crate::flatten::Unbuilt>,
    /// What every name starts with (`pair.`) of each instance, or block's copy, making a set that
    /// a solid made outside it is made of (#668): a set the solid names, or one its set's body
    /// reads, however deep.  A set only claimed over or measured is not here.
    pub(crate) made_of: BTreeSet<String>,
    /// Each set the document can name, by that name, and the statement making it.
    pub sets: BTreeMap<String, StmtId>,
    /// Each number a `fix` held, with the path of the statement holding it: whose `fix` it was.
    /// A gauge makes no constraint, so no `of_constraint` site says so.
    pub holds: Vec<(u32, InstPath)>,
    /// Each root choice an orientation recorded (`Sketch::branches`' key), with the path of the
    /// statement choosing it.
    pub chosen: Vec<(String, InstPath)>,
    /// The points nothing seeded (#904 A13), each where its creation order scattered it: what
    /// the seeds say no side of (`program::crossed_seeds`).
    pub unseeded: BTreeSet<usize>,
    /// The corner rounds (by index in `Sketch::rounds`) whose turn was read off a corner nothing
    /// seeded (#904 B14): what `program::rounds::placed` reads again where the drawing's
    /// statements put the corner.
    pub(crate) loose: Vec<u32>,
    /// Each body statement joining a solid to a body (`hub union part`), by the body and the
    /// solid joined (#961): where what is said of that term is said.
    pub(crate) joined: BTreeMap<(usize, usize), Site>,
}

/// A defined relation word as a statement wrote it — see `SourceMap::word_of`.
#[derive(Clone, Debug, PartialEq)]
pub struct WordUse {
    pub word: String,
    /// The entities the statement's operands named, in written order: two of an infix word —
    /// but for a set (§6.21), which is no entity and stands in `sets`.
    pub ops: Vec<EntRef>,
    /// The parentheses' text as written (`d: 5mm`), or empty.
    pub args: String,
    /// The operands that are sets, each by its place among the operands and its name as written.
    pub sets: Vec<(usize, String)>,
}

/// One component instance as expanded — see `SourceMap::instances`.
#[derive(Clone, Debug)]
pub struct Instanced {
    pub path: InstPath,
    /// `leg.`, `g.t.r.`: what every name it made starts with.
    pub prefix: String,
    /// Which of the program's components (`Program::components`).
    pub comp: usize,
    /// Whether its body was expanded onto the sheet.  One written in place inside a curve is
    /// bound and never drawn (`flatten::InstanceInfo::drawn`), and its path is empty.
    pub drawn: bool,
}

impl Instanced {
    /// Whether a site with this path stands inside the instance, however deep.
    pub fn contains(&self, path: &InstPath) -> bool {
        path.0.starts_with(&self.path.0)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Made {
    Ent(EntRef),
    Con(u32),
    /// A gauge or a flag: it names something already in the map rather than making anything.
    Gauge,
}

impl SourceMap {
    /// **What `asked` names through a name that is another's** (#904 B9): each such name under it,
    /// as asked, and the name it is — `arm.ends.foot` the point `arm.a`, `arm.ends` every member
    /// of the group that names geometry, a group's within it too.  Nothing for a name that is its
    /// own; an instance's formals are read each by its own name, never listed under the instance,
    /// which would say again what it was given.
    pub fn read_through(&self, asked: &str) -> Vec<(String, String)> {
        let mut out = Vec::new();
        // (a name of a name: each step reads one, and a chain past any document's is a cycle)
        let mut left = vec![(asked.to_string(), asked.to_string(), 0)];
        while let Some((shown, name, deep)) = left.pop() {
            if deep > 64 {
                continue;
            }
            // the longest part of it that is another's name, and what follows
            let cuts = name.char_indices().filter(|(_, c)| matches!(c, '.' | '[')).map(|(k, _)| k);
            let found = std::iter::once(name.len()).chain(cuts.collect::<Vec<_>>().into_iter().rev())
                .find_map(|k| self.called.get(&name[..k]).map(|to| format!("{to}{}", &name[k..])));
            if let Some(to) = found {
                out.push((shown.clone(), to.clone()));
                left.push((shown, to, deep + 1));
                continue;
            }
            let under = format!("{name}.");
            if self.instances.iter().any(|i| i.prefix == under) {
                continue;
            }
            for (k, _) in self.called.range(under.clone()..).take_while(|(k, _)| k.starts_with(&under)) {
                left.push((format!("{shown}{}", &k[name.len()..]), k.clone(), deep + 1));
            }
        }
        out.sort();
        out.dedup();
        out
    }

    pub fn ent_named(&self, n: &str) -> Option<EntRef> {
        self.by_name.get(n).copied()
    }

    /// The hidden points sets are read at (`flatten::is_probe`): a region solid's, an envelope's,
    /// held where the elaboration put them and named by keys no document writes.
    pub(crate) fn probes(&self) -> BTreeSet<EntRef> {
        // and the points bound along curves (#74), put where their bounds are read
        let hidden = |k: &str| crate::flatten::is_probe(k)
            || crate::syntax::bound_name(k).is_some();
        self.by_name.iter().filter(|(k, _)| hidden(k)).map(|(_, &e)| e).collect()
    }

    /// Every pair of faces read apart where the drawing is seeded, `apart`'s and `pruned`'s
    /// alike (`flatten::read_apart`): the statement, the solid, the faces and their layer.
    pub(crate) fn read_apart(&self)
        -> impl Iterator<Item = (crate::syntax::Span, &str, [&str; 2], usize)> + '_ {
        crate::flatten::read_apart(&self.apart, &self.pruned)
    }

    /// Every entity named under `prefix` — what one use of a set made (§6.21).
    pub(crate) fn ents_under(&self, prefix: &str) -> Vec<EntRef> {
        let mut out: Vec<EntRef> = self
            .by_name
            .range(prefix.to_string()..)
            .take_while(|(n, _)| n.starts_with(prefix))
            .map(|(_, &e)| e)
            .collect();
        out.sort();
        out.dedup();
        out
    }

    /// Whether `name` is geometry the compiler made for a statement, which no reader is told.
    pub fn is_private_path(&self, name: &str) -> bool {
        self.private_names.keys().any(|p| {
            let public = public_path(p);
            [p.as_str(), public.as_str()].iter().any(|p| crate::vocab::reaches(name, p))
        })
    }

    /// Resolve an externally authored path, including repeated members and entity fields.
    /// The longest entity prefix wins; `line.p1` can refer to an unnamed endpoint.
    pub fn entity_path(&self, sk: &Sketch, name: &str) -> Option<EntRef> {
        if self.is_private_path(name) { return None; }
        if let Some(e) = self.ent_named(name) { return Some(e) }
        let mut best = None;
        for (key, &e) in &self.by_name {
            let key = public_path(key);
            if name == key { return Some(e) }
            if let Some(fields) = name.strip_prefix(&format!("{key}.")) {
                if best.as_ref().is_some_and(|(len, _)| *len >= key.len()) { continue }
                let path = fields.split('.').map(|s| crate::syntax::Seg::Field(crate::syntax::Name::new(s))).collect::<Vec<_>>();
                if let Ok(e) = super::resolve::follow(sk, e, &path) { best = Some((key.len(), e)); }
            }
        }
        best.map(|(_, e)| e)
    }

    pub fn made_by(&self, s: StmtId) -> &[Made] {
        self.made.get(&s).map(|v| v.as_slice()).unwrap_or(&[])
    }

    pub fn site_of(&self, e: EntRef) -> Option<&Site> {
        self.of_entity.get(&e)
    }

    pub fn site_of_constraint(&self, id: u32) -> Option<&Site> {
        self.of_constraint.get(&id)
    }

    /// The defined word constraint `id`'s statement was written with, where it was one (§9.9).
    pub fn word_of(&self, id: u32) -> Option<&WordUse> {
        self.words.get(&id)
    }

    /// Constraint `id`'s statement was written with `word`.
    pub(super) fn say(&mut self, id: u32, word: Option<WordUse>) {
        self.words.extend(word.map(|w| (id, w)));
    }

    /// Bind a resolution key and record its display and writeback eligibility.
    pub(crate) fn bind(&mut self, name: &str, e: EntRef, named: Named) {
        self.by_name.insert(name.to_string(), e);
        if named.shown() {
            self.names.entry(e).or_default().push(name.to_string());
        }
        if named.writable() {
            self.writable.insert(e);
        }
    }

    /// Every key an entity was bound under, the anonymous ones included — what a ring's copies
    /// are paired with their representative's by.
    pub(crate) fn keys(&self) -> impl Iterator<Item = (&String, EntRef)> {
        self.by_name.iter().map(|(k, &e)| (k, e))
    }

    /// What the source calls an entity, where it calls it anything.
    pub fn name_of(&self, e: EntRef) -> Option<&String> {
        self.names.get(&self.called(e))?.first()
    }

    /// `name_of` as a reader is told it (`vocab::said_path`): what every report and message says,
    /// never a key.
    pub fn said(&self, e: EntRef) -> Option<String> {
        if let Some(set) = self.set_of.get(&e) {
            return Some(set.clone());
        }
        // a point bound along a curve (#74) goes by the name its statement binds
        self.name_of(e).and_then(|n| match crate::syntax::bound_name(n) {
            Some(q) => Some(q.rsplit('.').next().unwrap_or(q).to_string()),
            None => crate::vocab::said_path(n),
        })
    }

    /// `said` of every entity a statement made, no two alike: where two blocks of one scope make
    /// one name, each past the first is numbered as the report numbers it (`vocab::told_apart`).
    pub fn said_each(&self) -> BTreeMap<EntRef, String> {
        let (keys, ents): (Vec<&str>, Vec<EntRef>) = self.of_entity.keys()
            .filter_map(|&e| Some((self.name_of(e)?.as_str(), e))).unzip();
        ents.into_iter().zip(crate::vocab::told_apart(&keys))
            .filter_map(|(e, n)| Some((e, n?))).collect()
    }

    /// The same, where a statement may also be **written** with it — so `None` for one copy of a
    /// block, which the source calls `#3.0.p` and cannot say.
    pub(crate) fn writable_name(&self, e: EntRef) -> Option<&String> {
        self.writable.contains(&self.called(e)).then(|| self.name_of(e)).flatten()
    }

    /// The entity whose name `e` goes by: the point a twin is of, the preimage an image is of
    /// (#578), else `e`.
    fn called(&self, e: EntRef) -> EntRef {
        let e = self.read_as.get(&e).copied().unwrap_or(e);
        let e = self.image_of.get(&e).copied().unwrap_or(e);
        self.twin_of.get(&e).copied().unwrap_or(e)
    }

    /// Every entity a statement made, in the order `program::build` made them — the declaration's
    /// own entity first, then the children it minted.  Two callers walk it for that reason
    /// (`edit::commit_seeds`, `edit::reconcile`), so the order is stated once, here.
    pub(crate) fn ents_made_by(&self, s: StmtId) -> impl Iterator<Item = EntRef> + '_ {
        self.made_by(s).iter().filter_map(|m| match *m {
            Made::Ent(e) => Some(e),
            _ => None,
        })
    }

    /// `e` was made by whichever statement made `of`, after everything else that statement
    /// made: a swept solid's stock, split off when a feature first names the solid.
    pub(super) fn also_made(&mut self, of: EntRef, e: EntRef) {
        let Some(site) = self.of_entity.get(&of).cloned() else { return };
        self.made.entry(site.stmt).or_default().push(Made::Ent(e));
        self.of_entity.insert(e, site);
    }

    /// Everything said of `from` said of `to` instead: its names, its site and what its statement
    /// made — a spline over points in space being the curve traced in space it is (#363 S3).
    pub(super) fn moved(&mut self, from: EntRef, to: EntRef) {
        for e in self.by_name.values_mut().filter(|e| **e == from) {
            *e = to;
        }
        self.read_as.insert(from, to);
        if let Some(n) = self.names.remove(&from) {
            self.names.insert(to, n);
        }
        if self.writable.remove(&from) {
            self.writable.insert(to);
        }
        if let Some(site) = self.of_entity.remove(&from) {
            self.of_entity.insert(to, site);
        }
        for m in self.made.values_mut().flatten() {
            if *m == Made::Ent(from) {
                *m = Made::Ent(to);
            }
        }
    }

    /// Constraint `id` is no more: what made it made the rest.
    pub(super) fn forget_constraint(&mut self, id: u32) {
        self.of_constraint.remove(&id);
        for m in self.made.values_mut() {
            m.retain(|x| *x != Made::Con(id));
        }
    }

    pub(super) fn record(&mut self, st: &crate::ir::Statement, what: Made) {
        let site = Site { stmt: st.id, span: st.span, path: InstPath(st.path.clone()) };
        match what {
            Made::Ent(e) => {
                self.of_entity.insert(e, site);
            }
            Made::Con(id) => {
                self.of_constraint.insert(id, site);
            }
            Made::Gauge => {}
        }
        self.made.entry(st.id).or_default().push(what);
    }
}

pub use crate::vocab::public_path;

/// A sketch, where each of its parts came from, and what was wrong with the program.
#[derive(Clone, Default)]
pub struct Elaborated {
    pub sketch: Sketch,
    pub map: SourceMap,
    pub diags: Vec<Diag>,
    /// The document's load scenarios (#510 P4), in the order written: read over the drawing,
    /// adding nothing to it.
    pub scenarios: Vec<super::Stated>,
    /// The masses and volumes the drawing states (#510), in the order written: each a row the
    /// solve holds, or a claim judged after it (`report::measure_answers`).
    pub measures: Vec<super::MeasureStated>,
    /// Every number the document names, worked out while elaborating (#596), by absolute name:
    /// what `report::value_text` says and `--where` reads beside the geometry.
    pub values: std::collections::BTreeMap<String, crate::flatten::Valued>,
    /// Every claim over values, judged before the solve (#596), in the order walked.
    pub value_claims: Vec<crate::flatten::ValueClaimed>,
    /// Every claim over measurements of the solved drawing (#940), in the order walked: judged
    /// after the solve by `program::judge_measured`.
    pub measured_claims: Vec<crate::flatten::MeasuredClaim>,
    /// Every claim over a set of faces (#993), in the order walked: judged after the solve by
    /// `program::judge_faces`.
    pub face_claims: Vec<crate::flatten::FacesClaimed>,
    /// The program every span in here indexes.  Carried rather than borrowed: a span without the
    /// text it cuts is a pair of numbers about nothing, an edit needs the statements as well as
    /// the characters, and the caller that most needs all of it is across an ABI where a borrow
    /// cannot follow.
    pub program: Program,
    /// Whether the sketch has been moved out.  There was only ever one, and a second taker would
    /// get an empty sketch that looked like a real one.
    pub taken: bool,
    /// Every parameter of the drawing where a gesture took hold of it, until it is let go
    /// (`edit::let_go`): the front end's, across an ABI where only the handle is held.
    pub held: Vec<f64>,
}

impl Elaborated {
    /// The source every span indexes.
    pub fn text(&self) -> &str {
        self.program.text()
    }

    /// Update source and spans after a numeric edit without rebuilding the sketch.
    /// The caller must preserve statement order and identity. Return false without
    /// changes if parsing fails or a mapped statement disappears.
    pub fn retext(&mut self, text: &str) -> bool {
        let Some(prog) = reparse(text, &self.program) else { return false };
        let at = spans(&prog);
        // "the same statements" is the caller's claim; if it is false, refuse rather than quietly
        // dropping what the map knows.  The caller then elaborates, which is always correct.
        if !self.sites().all(|s| at.contains_key(&s.stmt)) {
            return false;
        }
        self.restamp(&at, Keep::All);
        self.program = prog;
        true
    }

    /// Adopt appended statements for geometry already in the sketch. `made` matches
    /// the appended statements in order. Reparse and update spans without rebuilding;
    /// return false without changes if parsing fails or too few statements remain.
    pub fn adopt(&mut self, text: &str, made: &[Made]) -> bool {
        let Some(prog) = reparse(text, &self.program) else { return false };
        let body: Vec<_> = prog.root().body.iter().filter(|st| {
            prog.preview.is_none_or(|preview| preview.contains(st.span.lo))
        }).collect();
        if body.len() < made.len() {
            return false;
        }
        let tail = &body[body.len() - made.len()..];
        // a statement may have gone as well as arrived, and one that went takes its entries with it
        self.restamp(&spans(&prog), Keep::Live);
        for (st, m) in tail.iter().zip(made) {
            let site = Site { stmt: st.id, span: st.span, path: InstPath::default() };
            match *m {
                Made::Ent(r) => {
                    if let StmtKind::Decl(d) = &st.kind {
                        self.map.bind(&d.name.key().text, r, d.name.named());
                    }
                    self.map.of_entity.insert(r, site);
                }
                Made::Con(id) => {
                    self.map.of_constraint.insert(id, site);
                }
                Made::Gauge => {}
            }
            self.map.made.entry(st.id).or_default().push(*m);
        }
        self.program = prog;
        true
    }

    /// Every site in the map: what the drawing was made from, entities and constraints alike.
    fn sites(&self) -> impl Iterator<Item = &Site> {
        self.map.of_entity.values().chain(self.map.of_constraint.values())
            .chain(self.map.joined.values())
    }

    /// Point every site at where its statement now is.  The one mechanism `retext` and `adopt`
    /// share: both take a source the core spliced and have to bring the map onto it.
    fn restamp(&mut self, at: &BTreeMap<StmtId, Span>, keep: Keep) {
        if keep == Keep::Live {
            self.map.of_entity.retain(|_, s| at.contains_key(&s.stmt));
            self.map.of_constraint.retain(|_, s| at.contains_key(&s.stmt));
            self.map.joined.retain(|_, s| at.contains_key(&s.stmt));
        }
        for s in self.map.of_entity.values_mut().chain(self.map.of_constraint.values_mut())
            .chain(self.map.joined.values_mut()) {
            if let Some(&sp) = at.get(&s.stmt) {
                s.span = sp;
            }
        }
    }

    /// Whether the program said anything the elaborator could not honour.  A warning does not
    /// count: an expression that will not compute is a thing to report, not a thing to refuse.
    pub fn ok(&self) -> bool {
        !self.diags.iter().any(|d| d.severity() == Severity::Error)
    }

    pub fn errors(&self) -> impl Iterator<Item = &Diag> {
        self.diags.iter().filter(|d| d.severity() == Severity::Error)
    }
}
/// What to do with a site whose statement is no longer in the program.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Keep {
    /// Every site's statement is expected to still be there; the caller has already checked.
    All,
    /// A statement may have been deleted, and its sites go with it.
    Live,
}

/// Parse a source that is expected to be good.  `None` when it is not: both callers are taking a
/// text the core itself just spliced, so a parse error means the splice was wrong, and the answer
/// is to refuse and let the caller elaborate from scratch.
fn reparse(text: &str, like: &Program) -> Option<Program> {
    let (mut prog, errs) = crate::syntax::parse(text);
    // the same modules, from the texts already in hand: a re-parse asks the host nothing
    let linked = crate::modules::relink(&mut prog, like);
    (errs.is_empty() && linked.is_empty()).then_some(prog)
}

/// Where every statement in a program sits, blocks included — a statement inside one is still
/// reached by its id.
pub(super) fn spans(prog: &Program) -> BTreeMap<StmtId, Span> {
    prog.stmts().map(|st| (st.id, st.span)).collect()
}

// Object file schema.
crate::record!(Elaborated { sketch, map, diags, scenarios, measures, values, value_claims, measured_claims, face_claims,
    taken; program, held });
crate::record!(InstPath { 0 });
crate::record!(Instanced { path, prefix, comp, drawn });
crate::choice!(Made { Ent(a0), Con(a0), Gauge });
crate::record!(Site { stmt, span, path });
crate::record!(WordUse { word, ops, args, sets });
crate::record!(SourceMap { private_names, called, of_entity, of_constraint, words, names, writable, by_name, made,
    drawn, twin_of, image_of, read_as, set_of, held_within, instances, unfaced, apart, flush, pruned, unmade, along, every, unread,
    unbuilt, sets, made_of, holds, chosen, unseen,
    unseeded, joined, loose; counted });
