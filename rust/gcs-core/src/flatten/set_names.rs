//! **What a set's body names that nothing is** (#1908): `t := { p | p in nob }`, `nob` nothing.  A
//! set is a predicate, its body applied at each use (`sets`), so a name in one nothing uses was
//! read nowhere and said nowhere.  Each set written is read once every name is known, used or not:
//! a name that is nothing is E101 where it is written, and what a use makes of the statement naming
//! it is quiet, as what reads any other name already said to be nothing is (`SetState::said`).
//!
//! **And its numbers, its words and its calls** (#1917), read before any use of it is expanded
//! (`Walk::set_reads`): a number for nothing, a relation word nothing defines, a call given what
//! its component does not take, a direction that is none.  Each is said at the author's own text, in
//! the words a statement of the document's is refused in, and the set is **broken**
//! (`SetState::broken`): a use of it is quiet, where it would be refused at the use, or at the
//! brace, for what the body says.  So is a name for the **wrong kind** of thing (#1934, `set_kinds`).
//!
//! What is read is what the body says to `resolve`: a set of a component's body with its formals
//! bound, once for each instance, and never the names the set binds or declares itself, which are
//! made at a use.  A set in a component no document makes is not read, as nothing of it is.

use super::resolve::{rewrite_decl, rewrite_relation, Aliases};
use super::lists::{Item, Items};
use super::sets::Site;
use super::table::{Table, Vals};
use super::words::{param_kinds, word_args, Param};
use super::{Scope, Walk};
use crate::constraints::builtin_word;
use crate::model::EntKind;
use crate::program::Code;
use crate::syntax::{Arg, Block, BlockKind, InstVal, OpArg, ParamDecl, Ref, RelationForm, Seg,
                    SetLit, Span, Stmt, StmtKind, Ty, Written};
use std::cell::{Cell, OnceCell, RefCell};
use std::collections::{BTreeMap, BTreeSet};

/// The names a set's body declares or binds, wherever in it.
fn own(body: &[Stmt], out: &mut BTreeSet<String>) {
    for st in body {
        out.extend(st.kind.bound_name().map(|n| n.text.clone()));
        match &st.kind {
            StmtKind::Block(b) => {
                out.extend(b.binder.iter().map(|n| n.text.clone()));
                out.extend(b.over.iter().flat_map(|o| o.walks()).map(|(n, _)| n.text.clone()));
                out.extend(b.items.iter().map(|i| i.var.text.clone()));
                own(&b.body, out);
            }
            StmtKind::Set(s) => {
                out.insert(s.lit.bound.text.clone());
                own(&s.lit.body, out);
            }
            StmtKind::Relation(r) => {
                let binders = r.form.written().into_iter().flat_map(|w| w.binders());
                out.extend(binders.map(|(n, _)| n.text.clone()));
                let args = r.form.written().into_iter().flat_map(|w| &w.args);
                out.extend(args.filter_map(|a| match a {
                    OpArg::Over { key, .. } | OpArg::Within { key, .. }
                    | OpArg::Slot { key, .. } => Some(key.text.clone()),
                    _ => None,
                }));
            }
            _ => {}
        }
    }
}

impl Walk<'_> {
    /// Each name the body of a set reads that is nothing, said once (E101), and where
    /// (`SetState::said`): but one read through a name in `failed`, said already.
    pub(super) fn set_names(&mut self, alias: &BTreeMap<String, String>,
                            failed: &BTreeSet<String>) {
        // (a trace's sets are its component's, read where that is called)
        if self.sym.is_some() || self.sets.made.is_empty() {
            return;
        }
        // (once: the standard datums are resolved after the document, with none of what it declares)
        if std::mem::replace(&mut self.sets.judged, true) {
            return;
        }
        // reading a datum here is no use of it: a frame's own are made only where one is
        let read = self.standard.read.borrow().clone();
        let mut found: Vec<(Span, Code, String)> = Vec::new();
        let tables = Tables::default();
        for site in self.sets.made.values().filter(|s| self.written_set(s)) {
            self.says(site, alias, failed, &tables, |says| {
                says.body(&site.lit().body);
                found.extend(says.found.take());
            });
        }
        *self.standard.read.borrow_mut() = read;
        found.sort_by_key(|(span, ..)| (span.lo, span.hi));
        for (span, code, why) in found {
            self.sets.said.insert(span);
            self.once(code, span, why);
        }
        // (a set made since the uses of the others were expanded)
        self.set_reads(alias);
    }

    /// **What the body of a set reads that is not there** (#1917), but for what it relates: each
    /// number, relation word, call and direction in it, said once where it is written, and the set
    /// broken (`SetState::broken`).  Before any use of it is expanded.
    pub(super) fn set_reads(&mut self, alias: &BTreeMap<String, String>) {
        // first whether any goes round to itself (#1932), which no reader of one may follow
        self.set_rings(alias);
        if self.sym.is_some() || self.sets.made.is_empty() {
            return;
        }
        let read = self.standard.read.borrow().clone();
        let none = BTreeSet::new();
        let mut found: Vec<(Span, Code, String)> = Vec::new();
        let (mut broken, mut miscalled) = (Vec::new(), BTreeSet::new());
        let tables = Tables::default();
        for (abs, site) in &self.sets.made {
            if let Some((at, why)) = self.of_a_group(site, alias) {
                found.push((at, Code::E103, why));
                broken.push(abs.clone());
                continue;
            }
            // given what is no number of its formal's, said at the argument: what the body makes of
            // that is no more to be said (#1952)
            if site.call().is_some() && self.formals_refused(&format!("{abs}.")) {
                broken.push(abs.clone());
            }
            // (a family of sets is called like any component, what it is given held to what its
            // body asks of it, #1952, and its own body read with nothing for what is refused)
            let mut refused: Vec<String> = Vec::new();
            if let Some((call, sc)) = site.call().filter(|(c, _)| !self.of_library(c.span)) {
                self.says_in(site.lit(), sc, BTreeSet::new(), alias, &none, &tables, |says| {
                    says.called(call);
                    if !says.found.borrow().is_empty() {
                        broken.push(abs.clone());
                        miscalled.insert(format!("{abs}."));
                    }
                    refused.extend(says.refused(call).iter().map(|f| format!("{abs}.{f}")));
                    found.extend(says.found.take());
                });
            }
            if !self.written_set(site) {
                continue;
            }
            let trimmed = (!refused.is_empty()).then(|| {
                let mut alias = alias.clone();
                refused.iter().for_each(|key| {
                    alias.remove(key);
                });
                alias
            });
            self.says(site, trimmed.as_ref().unwrap_or(alias), &none, &tables, |says| {
                says.drawn.set(self.sets.lowered.contains_key(abs));
                says.reads(&site.lit().body);
                if says.quiet.get() || !says.found.borrow().is_empty() {
                    broken.push(abs.clone());
                }
                found.extend(says.found.take());
            });
        }
        *self.standard.read.borrow_mut() = read;
        self.sets.broken.extend(broken);
        let swept = self.sets.swept.iter().filter(|(_, set)| self.sets.broken.contains(*set));
        let unmade: Vec<String> = swept.map(|(solid, _)| solid.clone()).collect();
        self.sets.unmade.extend(unmade);
        self.miscalled(&miscalled);
        found.sort_by_key(|(span, ..)| (span.lo, span.hi));
        for (span, code, why) in found {
            self.once(code, span, why);
        }
    }

    /// Whether a number given under `key` was refused (`Checks::refused_formals`).
    fn formals_refused(&self, key: &str) -> bool {
        self.checks.refused_formals.range::<str, _>((std::ops::Bound::Included(key),
                                                     std::ops::Bound::Unbounded))
            .next().is_some_and(|n| n.starts_with(key))
    }

    /// **What a call given what its body does not take makes none of** (#1952), `of` each such
    /// instance by what its names start with: the library's own statements made once for it
    /// (`sets::instance_part`) would say the same in the library's text.
    fn miscalled(&mut self, of: &BTreeSet<String>) {
        if of.is_empty() {
            return;
        }
        let mut kept = super::emitted::Emitted::default();
        for one in std::mem::take(&mut self.out).into_held() {
            if !of.iter().any(|i| one.2.prefix().starts_with(i.as_str()))
                || !self.of_library(one.0.span) {
                kept.push_held(one);
            } else if let StmtKind::Decl(d) = &one.0.kind {
                self.sets.unmade.insert(d.name.key().text.clone());
            }
        }
        self.out = kept;
    }

    /// Why the set at `site`, whosever it is, can hold no point: its body relates one to a list or
    /// a group a word was given (`shell(t: 1mm) fs`), said where the use wrote it.
    fn of_a_group(&self, site: &Site, alias: &BTreeMap<String, String>) -> Option<(Span, String)> {
        if self.words.use_aliases.is_empty() {
            return None;
        }
        let sc = site.scope();
        let mut ops = site.lit().body.iter().filter_map(|st| match &st.kind {
            StmtKind::Relation(r) => r.form.written(),
            _ => None,
        }).flat_map(|w| &w.ops).filter(|r| r.path.is_empty());
        ops.find_map(|r| {
            let key = sc.prefixes.iter().map(|p| format!("{p}{}", r.root.text))
                .find(|k| self.words.use_aliases.contains(k))?;
            let abs = alias.get(&key).filter(|abs| self.group_names.contains(*abs))?;
            self.no_faces(r, sc, abs, alias)
        })
    }

    /// Whether the statement `k`, read in `sc`, uses a set that is broken (`Walk::set_reads`): it
    /// says nothing, and nothing of it is stated.
    pub(super) fn uses_broken(&self, k: &StmtKind, sc: &Scope, alias: &dyn Aliases) -> bool {
        if self.sets.broken.is_empty() {
            return false;
        }
        let broken = |r: &Ref| self.look(alias).raw(r, sc)
            .is_some_and(|(abs, _)| self.sets.broken.contains(&abs));
        match k {
            StmtKind::Relation(r) => r.form.written().is_some_and(|w| w.ops.iter().any(broken)
                || w.binders().any(|(_, d)| broken(d))),
            StmtKind::Measured(m) => m.refs().into_iter().any(broken),
            _ => false,
        }
    }

    /// `f` told the reading of the set at `site`.
    fn says(&self, site: &Site, alias: &BTreeMap<String, String>, failed: &BTreeSet<String>,
            tables: &Tables, f: impl FnOnce(&Says)) {
        let mut names = BTreeSet::from([site.lit().bound.text.clone()]);
        own(&site.lit().body, &mut names);
        self.says_in(site.lit(), site.scope(), names, alias, failed, tables, f);
    }

    /// `f` told the reading in `sc` of what the set `lit` or the call making it says, `names` its
    /// own.
    #[allow(clippy::too_many_arguments)]
    fn says_in(&self, lit: &SetLit, sc: &Scope, names: BTreeSet<String>,
               alias: &BTreeMap<String, String>, failed: &BTreeSet<String>,
               tables: &Tables, f: impl FnOnce(&Says)) {
        let sc = Scope { access: self.access.clone(),
                         typed: std::rc::Rc::new(self.typed.clone()), ..sc.clone() };
        let vals = Vals::over(sc.vals.clone());
        f(&Says { walk: self, sc: &sc, own: &names, vals: &vals, lit, alias, tables, failed,
                  rows: RefCell::default(), found: RefCell::default(), quiet: Cell::default(),
                  drawn: Cell::default() });
    }

    /// Whether the set at `site` is one an author wrote: not a face's of a solid (`faces`), nor the
    /// library's.
    fn written_set(&self, site: &Site) -> bool {
        let span = site.lit().span;
        !site.scope().edges() && span.lo < span.hi && !self.of_library(span)
    }

    /// Whether the text at `span` is the library's.
    pub(super) fn of_library(&self, span: Span) -> bool {
        self.prog.source_at(span.lo as usize).0
            .is_some_and(|k| crate::modules::is_std(&self.prog.modules[k].name))
    }
}

/// Why what was worked out was not, where its dimensions are what is wrong.
fn mixed<T>(worked: Result<T, crate::expr::ExprError>) -> Option<String> {
    worked.err().filter(|e| e.fault == crate::expr::Fault::Dimension).map(|e| e.message)
}

/// What the sets of a pass are read by, each worked out once for them all.
#[derive(Default)]
struct Tables {
    /// Every declaration's kind (`Walk::declared_kinds`).
    kinds: OnceCell<BTreeMap<String, EntKind>>,
    /// Every name a call or a use bound, whatever became of it (`Walk::aliases`).
    bound: OnceCell<BTreeSet<String>>,
}

/// One set's body read (`Walk::set_names`, `Walk::set_reads`).
pub(super) struct Says<'s, 'w, 'a> {
    pub walk: &'w Walk<'a>,
    pub sc: &'s Scope,
    /// See `own`.
    pub own: &'s BTreeSet<String>,
    /// The numbers its body reads.
    pub vals: &'s Vals,
    /// The set as it is written.
    pub lit: &'s SetLit,
    pub alias: &'s BTreeMap<String, String>,
    tables: &'s Tables,
    failed: &'s BTreeSet<String>,
    /// Of each block being read over a list of numbers, what it calls an item, and the items.
    rows: RefCell<BTreeMap<String, Vec<Item>>>,
    found: RefCell<Vec<(Span, Code, String)>>,
    /// Whether it reads what was said to be nothing where it is defined.
    quiet: Cell<bool>,
    /// Whether the set is drawn, as a circle is (`Walk::lower_circle`): its number is stated once,
    /// and may be given its limits there as any dimension's may.
    drawn: Cell<bool>,
}

/// What a number's text reads that is no number (`Says::unread`).
enum Unread {
    /// A name, and why it is none, as a dimension of the document's is told.
    Nothing(String, (Code, String)),
    /// What was said where it is defined.
    Said,
}

impl Says<'_, '_, '_> {
    fn body(&self, body: &[Stmt]) {
        for st in body {
            self.statement(&st.kind);
        }
    }

    fn statement(&self, k: &StmtKind) {
        let look = self.walk.look(self.alias);
        let fix = |r: &mut Ref, _: &mut Vec<(Code, Span, String)>| self.name(r);
        match k {
            StmtKind::Relation(rel) => {
                let mut rel = rel.clone();
                if let RelationForm::Written(w) = &mut rel.form {
                    // the frame a sweep is under
                    for a in &w.args {
                        if let OpArg::Named(n, Arg::Ref(r)) = a {
                            if n.text == "under" {
                                self.name(r);
                            }
                        }
                    }
                    // (a distance's direction is judged with its number, `arguments`)
                    let distance = w.word.text == "distance";
                    w.args.retain(|a| match a {
                        OpArg::Some { .. } => false,
                        OpArg::Named(n, _) => !(distance && n.text == "along"),
                        _ => true,
                    });
                }
                rewrite_relation(&mut rel, self.sc, look, &mut Vec::new(), &fix);
            }
            StmtKind::Decl(d) => {
                rewrite_decl(&mut d.clone(), self.sc, look, &mut Vec::new(), &fix);
            }
            StmtKind::Measured(m) => m.refs().into_iter().for_each(|r| self.name(r)),
            StmtKind::Chain(c) => c.links.iter().for_each(|r| self.name(r)),
            StmtKind::Set(s) => self.body(&s.lit.body),
            StmtKind::Faces(s) => self.name(&s.of),
            StmtKind::Block(b) => {
                b.over.iter().flat_map(|o| o.walks()).for_each(|(_, r)| self.name(r));
                b.about.iter().for_each(|r| self.name(r));
                self.body(&b.body);
            }
            StmtKind::Instance(i) => self.call(i),
            _ => {}
        }
    }

    /// A call in the body, `p in Ball(o, 5mm)`: the component, and what is given for a formal that
    /// takes what is drawn.
    fn call(&self, inst: &crate::syntax::Instance) {
        let prog = self.walk.prog;
        let comp = match prog.resolve_component(&inst.component.text, self.sc.module) {
            Ok(k) => &prog.components[k],
            Err(m) => {
                self.found.borrow_mut().push((inst.component.span, Code::E103, m));
                return;
            }
        };
        let mut placed = comp.formals.iter();
        for a in &inst.args {
            let formal = match &a.label {
                Some(l) => comp.formals.iter().find(|f| f.name.text == l.text),
                None => placed.next(),
            };
            let drawn = formal.is_some_and(|f| matches!(f.ty, Ty::Ent(_) | Ty::Set | Ty::Path));
            if let InstVal::Ref(r) = &a.value {
                if drawn {
                    self.name(r);
                }
            }
        }
    }

    /// The numbers, words, calls and directions of `body` (`Walk::set_reads`).
    fn reads(&self, body: &[Stmt]) {
        for st in body {
            match &st.kind {
                StmtKind::Relation(rel) => {
                    let Some(w) = rel.form.written() else { continue };
                    match builtin_word(&w.word.text, w.fixity)
                        || w.word.text == crate::syntax::MARKER {
                        true => self.arguments(w),
                        false => self.defined(w),
                    }
                }
                StmtKind::Measured(m) => {
                    self.measured(m);
                    m.numbers_at().into_iter().for_each(|(t, at)| self.number(t, at));
                }
                StmtKind::Set(s) => self.reads(&s.lit.body),
                StmtKind::Block(b) => {
                    self.count(b);
                    let before = self.rows.borrow().clone();
                    if let Some(Ok((var, Items::Values(items)))) = self.walk.list_of(b, self.vals) {
                        self.rows.borrow_mut().insert(var.text.clone(), items);
                    }
                    self.reads(&b.body);
                    *self.rows.borrow_mut() = before;
                }
                StmtKind::Param(p) => self.definition(p),
                StmtKind::Instance(i) => self.given(i),
                _ => {}
            }
        }
    }

    /// What a relation in the language's own words is given.
    fn arguments(&self, w: &Written) {
        self.kinds(w);
        let number = |(t, at): &(String, Span)| self.number(t, *at);
        for a in &w.args {
            match a {
                OpArg::Dim(t, at) => self.number(t, *at),
                OpArg::Bound { hi, grow, .. } => hi.iter().chain(grow).for_each(number),
                OpArg::Within { lo, hi, .. } => std::iter::once(lo).chain(hi).for_each(number),
                OpArg::Over { ends: Some(ends), .. } => ends.iter().for_each(number),
                OpArg::Named(_, Arg::Dim { text, span }) => self.number(text, *span),
                // `along:` on a distance, a direction word or a line's or an axis's name
                OpArg::Named(n, Arg::Ref(r)) if n.text == "along" && w.word.text == "distance"
                    && r.direction_word().is_none() => {
                    let what = crate::syntax::ref_text(r);
                    // (a word retired is said where `along:` is, as it is on the sheet)
                    let at = match crate::constraints::retired_word(&what) {
                        Some(_) => n.span,
                        None => r.span,
                    };
                    match self.nothing(r) {
                        true => self.say(at, Code::E040,
                                         crate::program::no_direction(&what, Some(w))),
                        false => self.direction(n, r, w),
                    }
                }
                OpArg::Named(n, Arg::Ref(r)) if (n.text == "about" || n.text == "seen_from")
                    && self.nothing(r) => {
                    let (code, why) = self.walk.look(self.alias).missing(r, self.sc);
                    self.say(r.span, code, why);
                }
                _ => {}
            }
        }
    }

    /// A relation in a word a file defines, or none does.
    fn defined(&self, w: &Written) {
        let prog = self.walk.prog;
        let Some(k) = prog.resolve_word(&w.word.text, w.fixity, self.sc.module) else {
            return self.say(w.word.span, Code::E102, self.walk.no_word(w, self.sc.module));
        };
        // what its body asks of a thing drawn, a group or an instance is a use's to say
        w.ops.iter().for_each(|r| self.no_number_drawn(r));
        // (one whose definition is refused is said there)
        let Ok(kinds) = param_kinds(&prog.words[k]) else { return };
        match word_args(&prog.words[k], &kinds, w) {
            Err((code, at, m)) => self.say(at, code, m),
            Ok((values, _)) => for (name, (text, at)) in self.misgiven(k, &kinds, &values) {
                match kinds.get(name).copied().unwrap_or(Param::Number) {
                    // (each use of the set would state them anew, as a built-in word's)
                    Param::Number | Param::Passed if !self.drawn.get()
                        && crate::expr::limits::written(text, self.walk.units) =>
                        self.say(*at, Code::E103, super::values::NO_LIMITS.to_string()),
                    Param::Number => self.value(text, text, *at),
                    Param::Entity => {
                        let bare = crate::expr::unhomed(text);
                        let r = crate::syntax::reference_at(&bare, at.lo as usize)
                            .filter(|_| crate::constraints::Toward::of(&bare).is_none());
                        match r {
                            Some(r) if self.nothing(&r) => {
                                let (code, why) = self.walk.look(self.alias).missing(&r, self.sc);
                                self.say(r.span, code, why);
                            }
                            Some(r) => self.no_number_drawn(&r),
                            None => {}
                        }
                    }
                    _ => {}
                }
            },
        }
    }

    /// The `values` a use of the word `k` gives, each number that is not what the body reads it as
    /// said, as a statement's use is told (`Walk::misgiven`, #1970).
    fn misgiven<'v>(&self, k: usize, kinds: &BTreeMap<String, Param>,
                    values: &'v BTreeMap<String, (String, Span)>)
        -> &'v BTreeMap<String, (String, Span)> {
        let numbers = values.iter()
            .filter(|(n, _)| matches!(kinds.get(*n), Some(Param::Number | Param::Passed) | None));
        let is: BTreeMap<_, _> = numbers.filter_map(|(n, (text, _))| {
            Some((n.clone(), super::values::value_aff(text, self.vals, self.walk.units).ok()?.dim))
        }).collect();
        for (name, wants) in self.walk.misgiven(k, &is).iter() {
            let (text, at) = &values[name];
            if let Err(why) = is[name].require(*wants, name) {
                self.say(*at, Code::E103, format!("`{}`: {why}", crate::expr::unhomed(text)));
            }
        }
        values
    }

    /// What a call that makes a set gives for what is drawn (its numbers are said as any call's).
    fn called(&self, inst: &crate::syntax::Instance) {
        let prog = self.walk.prog;
        let Ok(k) = prog.resolve_component(&inst.component.text, self.sc.module) else { return };
        let comp = &prog.components[k];
        for (formal, a) in super::bindings::formals_of(comp, inst) {
            if let (Some(f), InstVal::Ref(r)) = (formal, &a.value) {
                self.actual(f, r);
            }
        }
        self.asked(inst, comp);
    }

    /// `r`, given by a call for its formal `f`, held to being drawn where that takes what is.
    fn actual(&self, f: &crate::syntax::Formal, r: &Ref) {
        if !matches!(f.ty, Ty::Ent(_) | Ty::Set | Ty::Path) || self.drawn_thing(r) {
            return;
        }
        if let Some((code, why)) = self.past_drawn(&f.name.text, r) {
            self.say(r.span, code, why);
        }
    }

    /// The formals of the call `inst` whose argument something was said at.
    fn refused(&self, inst: &crate::syntax::Instance) -> Vec<String> {
        let prog = self.walk.prog;
        let at: Vec<Span> = self.found.borrow().iter().map(|(at, ..)| *at).collect();
        let comp = prog.resolve_component(&inst.component.text, self.sc.module).ok();
        comp.into_iter().flat_map(|k| super::bindings::formals_of(&prog.components[k], inst))
            .filter(|(_, a)| matches!(&a.value, InstVal::Ref(r) if at.contains(&r.span)))
            .filter_map(|(f, _)| Some(f?.name.text.clone())).collect()
    }

    /// A call's numbers, and each argument that is for no formal of it.
    fn given(&self, inst: &crate::syntax::Instance) {
        let prog = self.walk.prog;
        let comp = match prog.resolve_component(&inst.component.text, self.sc.module) {
            Ok(k) => &prog.components[k],
            Err(m) => return self.say(inst.component.span, Code::E103, m),
        };
        for (formal, a) in super::bindings::formals_of(comp, inst) {
            let Some(f) = formal else {
                self.say(a.span, Code::E103,
                         format!("`{}` has no such parameter", inst.component.text));
                continue;
            };
            let text = match &a.value {
                InstVal::Expr(t) if matches!(f.ty, Ty::Ent(_) | Ty::Path) => {
                    self.say(a.span, Code::E103, super::bindings::no_entity(&f.name.text, t));
                    continue;
                }
                InstVal::Expr(t) => t.clone(),
                InstVal::Ref(r) => {
                    self.actual(f, r);
                    crate::syntax::ref_text(r)
                }
                _ => continue,
            };
            if f.ty.number() {
                self.value(&f.name.text, &text, a.span);
                if let Some(why) = self.misfit(&text, f.ty.dim(), &f.name.text) {
                    self.say(a.span, Code::E103, why);
                }
            }
        }
        self.asked(inst, comp);
    }

    /// How many copies a `repeat` makes, or the condition of a `when`.
    fn count(&self, b: &Block) {
        if let Some(items) = &b.items {
            let texts = items.list.iter().filter_map(|i| match &i.value {
                InstVal::Expr(t) => Some(t.clone()),
                InstVal::Ref(r) => Some(crate::syntax::ref_text(r)),
                _ => None,
            });
            let reads = texts.filter_map(|t| crate::expr::parse_in(&t, self.walk.units).ok())
                .flat_map(|p| p.body.deps()).collect();
            match self.unread(reads, false) {
                // (a name for nothing in a list of names is said as one)
                Some(Unread::Nothing(..)) => {
                    if let Some(Err((at, m))) = self.walk.list_of(b, self.vals) {
                        self.say(at, Code::E103, m);
                    }
                }
                Some(Unread::Said) => self.quiet.set(true),
                None => {}
            }
            return;
        }
        if b.over.is_some()
            || crate::expr::measurement_in(&b.count, self.walk.units).is_some() {
            return;
        }
        if b.kind != BlockKind::When {
            self.value(&b.count, &b.count, b.span);
            // (the number of copies has no unit)
            if let Ok(a) = super::values::value_aff(&b.count, self.vals, self.walk.units) {
                if let Err(why) = super::expand::plain((a.c, a.dim)) {
                    self.say(b.span, Code::E103, format!("`{}`: {why}", b.count));
                }
            }
            return;
        }
        let units = self.walk.units;
        let Ok(c) = crate::expr::parse_face_condition_in(&b.count, units) else { return };
        // (a name compared for what it stands for, `a != b`, is asked for no number)
        let compared = c.compared();
        let (stand, numbers): (BTreeSet<String>, BTreeSet<String>) = c.deps().into_iter()
            .partition(|n| compared.iter().any(|(c, _)| c == n));
        match self.unread(stand, false).or_else(|| self.unread(numbers, true)) {
            Some(Unread::Nothing(n, _)) => {
                let drawn = self.found(&n).then(|| (Code::E103, super::values::drawn_compared(&n)));
                let (code, why) = drawn
                    .unwrap_or_else(|| super::values::no_number(&n, self.vals, self.sc));
                self.say(b.head, code, format!("`{}`: {why}", b.count));
            }
            Some(Unread::Said) => self.quiet.set(true),
            None if c.deps().iter().all(|n| self.vals.contains_key(n)) => {
                if let Some(why) = mixed(crate::expr::decide_in(&c, self.vals)) {
                    self.say(b.head, Code::E103, format!("`{}`: {why}", b.count));
                }
            }
            None => {}
        }
    }

    /// A number the body defines, `w := nob`.
    fn definition(&self, p: &ParamDecl) {
        let Ok(e) = crate::expr::parse_in(&p.text, self.walk.units) else { return };
        let alone = crate::syntax::reference_at(&p.text, p.span.lo as usize);
        match self.unread(e.body.deps(), true) {
            Some(Unread::Nothing(n, (_, why))) => {
                // (one written as a name alone may be a name for what is drawn)
                let named = alone.as_ref().filter(|_| self.drawn(&n))
                    .and_then(|r| self.walk.what_is(self.alias, r, self.sc));
                if let Some(what) = named {
                    return self.say(p.span, Code::E103, format!("`{n}` is {what}, and `{} := …` \
                        gives it no second name: write `{n}` where it is read, or hand it to a \
                        component as an argument", p.name.text));
                }
                if self.found(&n) {
                    // (a name for a group, or for what nothing here knows, is left to a use)
                    if let Err(e) = super::values::value_aff(&p.text, self.vals, self.walk.units) {
                        if alone.is_none() || n.contains('.') {
                            self.say(p.span, Code::E103, format!("`{}`: {e}", p.name.text));
                        }
                    }
                    return;
                }
                let why = alone
                    .map_or(why, |r| self.walk.look(self.alias).missing(&r, self.sc).1);
                self.say(p.span, Code::E101, format!("`{}`: {why}", p.name.text));
            }
            Some(Unread::Said) => self.quiet.set(true),
            None => self.worked(&p.name.text, &e.body, p.span),
        }
    }

    /// Why the name `n`, past what the body makes or binds itself, is nothing: a member no item of
    /// a list has (`x.nosuch`, `x` in `rows`), or a call has none of.
    fn past_own(&self, n: &str) -> Option<String> {
        let Some((root, member)) = n.split_once('.') else {
            return self.own_drawn(n).then(|| super::values::undefined(n));
        };
        if let Some(items) = self.rows.borrow().get(root) {
            let has = |i: &Item| i.iter().any(|(m, _)| m.strip_prefix('.')
                .and_then(|m| m.strip_prefix(member))
                .is_some_and(|rest| rest.is_empty() || rest.starts_with('.')));
            let item = items.iter().find(|i| !has(i))?;
            return Some(match item.iter().any(|(m, _)| !m.is_empty()) {
                true => format!("no numeric member `{n}` in the group argument"),
                false => super::values::undefined(n),
            });
        }
        let call = self.lit.body.iter().find_map(|st| match &st.kind {
            StmtKind::Instance(i) if i.name.text == root => Some(i),
            _ => None,
        })?;
        let prog = self.walk.prog;
        let comp = &prog.components[prog.resolve_component(&call.component.text,
                                                           self.sc.module).ok()?];
        let mut made = BTreeSet::from(["std".to_string()]);
        own(&comp.body, &mut made);
        made.extend(comp.formals.iter().map(|f| f.name.text.clone()));
        let first = member.split('.').next().unwrap_or(member);
        (!made.contains(first)).then(|| super::values::undefined(n))
    }

    pub(super) fn say(&self, at: Span, code: Code, why: String) {
        self.found.borrow_mut().push((at, code, why));
    }

    /// A dimension's text, written at `at`.
    fn number(&self, text: &str, at: Span) {
        // (each use of the set would state it anew, `Walk::own_number`)
        if !self.drawn.get() && crate::expr::limits::written(text, self.walk.units) {
            return self.say(at, Code::E103, super::values::NO_LIMITS.to_string());
        }
        let Ok(p) = crate::expr::parse_in(text, self.walk.units) else { return };
        match self.unread(p.body.deps(), true) {
            Some(Unread::Nothing(_, (Code::E101, why))) => {
                self.say(at, Code::E101, format!("`{text}`: {why}"));
            }
            Some(Unread::Nothing(_, (code, why))) => self.say(at, code, why),
            Some(Unread::Said) => self.quiet.set(true),
            None => self.worked(text, &p.body, at),
        }
    }

    /// The arithmetic of a number every name of which is one, said where it mixes two dimensions.
    fn worked(&self, what: &str, body: &crate::expr::Ast, at: Span) {
        if body.deps().iter().all(|n| self.vals.contains_key(n)) {
            if let Some(why) = mixed(crate::expr::eval_in(body, self.vals)) {
                self.say(at, Code::E103, format!("`{what}`: {why}"));
            }
        }
    }

    /// A number worked out where it is written: a call's or a word's, or a count, `what` it is for.
    fn value(&self, what: &str, text: &str, at: Span) {
        let Ok(p) = crate::expr::parse_in(text, self.walk.units) else { return };
        match self.unread(p.body.deps(), true) {
            Some(Unread::Nothing(..)) => {
                let worked = super::values::value_aff(text, self.vals, self.walk.units);
                if let Err(e) = worked {
                    self.say(at, super::values::code_of(&e), format!("`{what}`: {e}"));
                }
            }
            Some(Unread::Said) => self.quiet.set(true),
            None => self.worked(what, &p.body, at),
        }
    }

    /// The first of the names `reads` a number reads that is none: no number, no unknown, nothing of
    /// the body's own.  What is drawn is none either where a `number` is asked for (#1934), and is
    /// taken where a name may stand for it.
    fn unread(&self, reads: BTreeSet<String>, number: bool) -> Option<Unread> {
        let (walk, sc) = (self.walk, self.sc);
        reads.into_iter().find_map(|n| {
            let root = n.split('.').next().unwrap_or(&n);
            if self.own.contains(root) || crate::syntax::hidden(root) {
                let rest: Vec<String> = n.split('.').skip(1).map(str::to_string).collect();
                if let Some(kind) = self.own_kind(root).filter(|_| number && !rest.is_empty()) {
                    let why = super::resolve::no_number_past(&n, kind, &rest);
                    return (!self.joint(kind, &rest)).then_some(Unread::Nothing(n, why));
                }
                return self.past_own(&n).map(|why| Unread::Nothing(n, (Code::E101, why)));
            }
            if self.vals.failed(&n) {
                return Some(Unread::Said);
            }
            let known = || sc.prefixes.iter().map(|p| format!("{p}{n}"))
                .any(|k| walk.values.contains_key(&k) || walk.unknowns.contains_key(&k));
            if !walk.unanswered_here(&n, self.vals, sc) || walk.held.names.contains_key(&n)
                || walk.checks.settled.contains(&n) || walk.parameter(&n, sc).is_some()
                || known() || walk.in_station(sc).is_some() {
                return None;
            }
            let r = Ref::indexed(&n, Span::default());
            let mut wrong = None;
            match walk.look(self.alias).raw(&r, sc) {
                Some((abs, rest)) if !walk.no_part(&abs, &rest, self.alias) => {
                    if !number || self.joint_value(&abs, &rest) {
                        return None;
                    }
                    // (a bare name is told as one nothing gives a number is, as a statement's is)
                    wrong = match n.contains('.') {
                        true => Some(walk.no_dimension(&n, (&abs, &rest), sc, self.alias)?),
                        false => None,
                    };
                }
                // through a call's argument, or a definition, said to be nothing
                None if self.through_nothing(root) => return Some(Unread::Said),
                _ => {}
            }
            let why = match super::values::out_of_reach(&n, self.vals, sc) {
                Some((Code::E101, why)) => why,
                // (an unknown of the drawing, which a component's body does not see)
                Some(_) => return None,
                None => super::values::undefined(&n),
            };
            let (code, why) = wrong.unwrap_or((Code::E101, why));
            // (said of it already, the set drawn as an element where it stands)
            let said = walk.diagnostics.iter().any(|d| self.lit.span.lo <= d.span.lo
                && d.span.hi <= self.lit.span.hi && d.message.ends_with(&why));
            Some(if said { Unread::Said } else { Unread::Nothing(n, (code, why)) })
        })
    }

    /// The kind `abs` is declared as.
    pub(super) fn declared_as(&self, abs: &str) -> Option<EntKind> {
        self.tables.kinds.get_or_init(|| self.walk.declared_kinds()).get(abs).copied()
            .or_else(|| self.walk.datum_kind(abs))
    }

    /// Whether `n` is found here, whatever it is.
    fn found(&self, n: &str) -> bool {
        self.walk.look(self.alias).find(&Ref::indexed(n, Span::default()), self.sc)
            .is_some_and(|(abs, rest)| !self.walk.no_part(&abs, &rest, self.alias))
    }

    /// Whether `n` is a name the body itself draws something by, or a call in it.
    fn own_drawn(&self, n: &str) -> bool {
        n == self.lit.bound.text || self.lit.body.iter().any(|st| match &st.kind {
            StmtKind::Decl(d) => d.name.key().text == n,
            StmtKind::Instance(i) => i.name.text == n,
            StmtKind::Set(s) => s.name.text == n,
            _ => false,
        })
    }

    /// Whether `n` names something drawn here.
    fn drawn(&self, n: &str) -> bool {
        self.walk.what_is(self.alias, &Ref::indexed(n, Span::default()), self.sc).is_some()
    }

    /// Whether it is a joint's value, a number any dimension reads (#398 D).
    fn joint_value(&self, abs: &str, rest: &[String]) -> bool {
        self.declared_as(abs).is_some_and(|kind| self.joint(kind, rest))
    }

    fn joint(&self, kind: EntKind, rest: &[String]) -> bool {
        kind == EntKind::Frame && *rest == [crate::constraints::JOINT_VALUE]
    }

    /// Whether `root` is a name bound here to what is nothing: a call's argument.
    pub(super) fn through_nothing(&self, root: &str) -> bool {
        let bound = || self.tables.bound.get_or_init(
            || self.walk.aliases.iter().map(|(k, ..)| k.clone()).collect());
        self.sc.prefixes.iter().map(|p| format!("{p}{root}"))
            .any(|key| !self.alias.contains_key(&key) && bound().contains(&key))
    }

    /// Whether `r` names nothing here, and nothing was said of it.
    fn nothing(&self, r: &Ref) -> bool {
        !self.own.contains(&r.root.text) && !crate::syntax::hidden(&r.root.text)
            && !self.through_nothing(&r.root.text)
            && !r.path.iter().any(|s| matches!(s, Seg::Index(_)))
            && self.walk.look(self.alias).find(r, self.sc)
                // (what a sign turns is judged by what it is, `What::Turned`)
                .is_none_or(|(abs, rest)| rest.last().is_none_or(|f| f != crate::syntax::OPPOSITE)
                    && self.walk.no_part(&abs, &rest, self.alias)
                    || self.walk.past_face_set(&abs, &rest).is_some())
    }

    /// What is wrong with `r`, where it names nothing.
    fn name(&self, r: &Ref) {
        let (walk, sc) = (self.walk, self.sc);
        // the body's own, a number, or an index only a use works out
        let indexed = r.path.iter().any(|s| matches!(s, Seg::Index(t)
            if super::values::value_dim(t, &*sc.vals, walk.units).is_err()));
        if self.own.contains(&r.root.text) || crate::syntax::hidden(&r.root.text) || indexed
            || sc.vals.contains_key(&crate::syntax::ref_text(r)) {
            return;
        }
        let look = walk.look(self.alias);
        let why = match look.find(r, sc) {
            Some((abs, mut rest)) => {
                // (what a sign turns is judged where a use states it, #1897)
                rest.retain(|s| s != crate::syntax::OPPOSITE);
                walk.past_face_set(&abs, &rest)
                    .or_else(|| walk.no_part(&abs, &rest, self.alias).then(|| look.missing(r, sc)))
            }
            None => Some(look.missing(r, sc)),
        };
        if let Some((code, why)) = why.filter(|_| !look.through_said(r, sc, self.failed)) {
            self.found.borrow_mut().push((r.span, code, why));
        }
    }
}
