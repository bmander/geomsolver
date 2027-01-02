//! **Applying a predicate** (#103): one routine for a relation word's use (§9.9) and a set's
//! (§6.21).  A predicate is a body over **parameters**, given where it is called (`Sphere(c, r:
//! 12mm)`, `above(d: 5mm)`), and **bound variables**, written where it is defined (`{ p | … }`,
//! `a above(d) b`) and filled where it is used (`q coincident ball`, `r above(d: 5mm) q`).  A
//! component instance is the case with none: its body is stated where it is written.
//!
//! A use is walked as an instance's body is — under a prefix of the use's own, so what the body
//! declares privately is made once per use — with each bound variable an alias of the operand the
//! use wrote, and the body's other names read in the scope the predicate closes over.  What it
//! makes is then **the use's**: every relation is stamped with the statement as written (its id,
//! its span, its claim, its placement), described as written (`Relation::word`), and every place
//! in it is the word's — so a fault in an expansion is said where the word is, and a dimension that
//! is a parameter keeps its argument's place, where its callout reads and edits it.  Declarations
//! stay the definition's, at the use's path.
//!
//! A use inside a body walked for its derivative (`Scope::twin`, `l tangent S`) is differentiated
//! too, at the same contact along the same line.

use super::*;
use crate::syntax::{Along, AlongBy, OpArg, Relation, Worded};

/// A predicate's use, as the statement wrote it.
pub(super) struct Use<'u> {
    pub st: &'u Stmt,
    pub rel: &'u Relation,
    pub path: &'u [PathStep],
    /// Where the statement is written: what the operands are read in.
    pub scope: &'u Scope,
    /// The word as written, where every place in the expansion goes.
    pub at: Span,
}

/// One walk of a predicate's body (`Walk::apply`): as itself, for only what it makes, or as its
/// derivative.
#[derive(Clone, Debug, Default)]
pub(super) enum Pass {
    #[default]
    Itself,
    Made,
    Along(Along),
}

/// What a use wrote for `r`, a name of the word it is read in (`A` of `A round(r) B`), however many
/// words handed it on — `None` where it is no word's (`bound`, `WordState::use_aliases`).
pub(super) fn given_a_word(aliases: &[(String, Ref, Scope)],
                           bound: &std::collections::BTreeSet<String>, r: &Ref, sc: &Scope)
    -> Option<Ref> {
    let given = |r: &Ref, sc: &Scope| {
        let key = sc.prefixes.iter().map(|p| format!("{p}{}", r.root.text))
            .find(|key| bound.contains(key))?;
        // (the innermost use's are the last bound)
        let (_, to, sc) = aliases.iter().rev().find(|(k, ..)| *k == key)?;
        let mut to = to.clone();
        to.path.extend(r.path.iter().cloned());
        Some((to, sc))
    };
    let (mut found, mut at) = given(r, sc)?;
    while let Some((next, sc)) = given(&found, at) {
        (found, at) = (next, sc);
    }
    Some(found)
}

impl From<Option<Along>> for Pass {
    fn from(a: Option<Along>) -> Pass {
        a.map_or(Pass::Itself, Pass::Along)
    }
}

/// One use's application in progress: the prefix its names are made under, the scope its body is
/// walked in, and where in the walk's output what it makes begins.
pub(super) struct Application {
    prefix: String,
    scope: Scope,
    from: usize,
    /// A set's (§6.21): what it makes is a relation in space (`Relation::space`).
    set: bool,
    /// The use of a set it is, where it puts a point on one (`Relation::used`), and where in the
    /// walk's output its body's own statements begin: a contact's place on its line is before them.
    used: Option<(crate::syntax::Used, usize)>,
}

/// An application whose body is being walked (`Walk::applying`).
struct Applied {
    prefix: String,
    scope: Scope,
    from: usize,
    set: bool,
    /// The use it is part of what a set says by, and where that begins (`Application::used`).
    used: Option<(crate::syntax::Used, usize)>,
    /// The sets it comes through, outermost first (`Worded::through`).
    through: Vec<String>,
    stamp: Worded,
    path: Vec<PathStep>,
}

impl Application {
    /// The prefix the application's names are made under.
    pub(super) fn prefix(&self) -> &str {
        &self.prefix
    }

    /// The scope the body is walked in.
    pub(super) fn scope(&self) -> &Scope {
        &self.scope
    }

    /// The application a set's use makes: its body's relations are in space (§6.21).
    pub(super) fn of_set(mut self) -> Application {
        self.set = true;
        self
    }

    /// A number the body reads by a name only the walk writes (`#grow`), worked out where the
    /// use is: a frame of its own over the closure's numbers, which may be the root's (#405).
    pub(super) fn give(&mut self, name: &str, value: Aff) {
        let mut vals = Vals::over(self.scope.vals.clone());
        vals.insert(name.to_string(), value);
        self.scope.vals = std::rc::Rc::new(vals);
    }
}

/// A reference standing for a name the application made under its prefix.
pub(super) fn local(text: impl Into<String>, span: Span) -> Ref {
    Ref { root: Name { text: text.into(), span }, path: Vec::new(), span }
}

impl<'a> Walk<'a> {
    /// An application begun for one use: the scope the predicate closes over, under a prefix of
    /// the use's own (`{where the use stands}#{statement}.u0.`), turned with the use where it
    /// stands in a ring's copy and dressed in its classes.  What the walk makes from here on is
    /// the use's.
    pub(super) fn begin(&mut self, u: &Use, closure: &Scope) -> Application {
        self.begin_nth(u, closure, 0)
    }

    /// `begin`, the `n`th of several applications one use makes (`S1 tangent(at: m) S2`, one per
    /// set), each under a prefix of its own.  The statement is the one the use was written as —
    /// in a body, its own and not the outer use's it carries (`PredWalk::written`), so two sets used
    /// in one body are applied apart.
    pub(super) fn begin_nth(&mut self, u: &Use, closure: &Scope, n: usize) -> Application {
        let id = u.scope.pred.written.unwrap_or(u.st.id);
        // the rows laying a curve on a face are uses of one statement, and applied apart (#1394)
        let n = n + u.rel.word.as_ref().and_then(|w| w.laid).unwrap_or(0) as usize;
        // a named use's (`rim := A round(r) B`) is under its label, which its faces' routes read
        let prefix = match &u.rel.name {
            Some(label) => keys::labelled(u.scope.prefix(), &label.text, id.0, n),
            None => match keys::rooted(u.scope.prefix()) {
                Some(root) => {
                    self.words.rooted += 1;
                    keys::application(root, id.0, keys::ROOTED + self.words.rooted)
                }
                None => keys::application(u.scope.prefix(), id.0, n),
            },
        };
        let mut scope = closure.clone();
        scope.pred.written = None;
        scope.prefixes.insert(0, prefix.clone());
        scope.block.copies = true;
        scope.stamps.anonymous = true;
        scope.block.cyc = None;
        scope.pred.pass = Pass::Itself;
        scope.pred.held = u.scope.pred.held;
        scope.block.ring = u.scope.block.ring.clone();
        for c in u.scope.stamps.class.0.iter().chain(&u.rel.class.0) {
            if !scope.stamps.class.has(c) {
                scope.stamps.class.0.push(c.clone());
            }
        }
        Application { prefix, scope, from: self.out.len(), set: false, used: None }
    }

    /// A name of the body, under the application's prefix, standing for what the use wrote.
    pub(super) fn bind_to_use(&mut self, app: &Application, name: &str, r: Ref, u: &Use) {
        let key = format!("{}{name}", app.prefix);
        self.words.use_aliases.insert(key.clone());
        self.words.arguments.insert(key.clone());
        self.aliases.push((key, r, u.scope.clone()));
    }

    /// The application puts the point `r`, read in `scope`, on the set `set` — what it is called,
    /// and whether that is no name of it: every relation it
    /// makes says so (`Relation::used`).
    pub(super) fn puts_on(
        &mut self, app: &mut Application, set: (String, bool), r: Ref, scope: &Scope, beside: bool,
    ) {
        let key = format!("{}{}", app.prefix, keys::ON_SET);
        self.words.use_aliases.insert(key.clone());
        self.words.arguments.insert(key.clone());
        // by its absolute name: a word in the body closes over another scope
        let point = local(key.clone(), r.span);
        self.aliases.push((key, r, scope.clone()));
        let (set, unnamed) = set;
        let used = crate::syntax::Used { key: app.prefix.clone(), set, unnamed, point, beside };
        app.used = Some((used, self.out.len()));
    }

    /// The derivative a use inherits — the line and contact of a body being walked for one,
    /// whether the use was written in it (`Scope::twin`) or set aside from it (`Relation::along`)
    /// — read again under the application's prefix.
    pub(super) fn inherited_twin(&mut self, app: &Application, u: &Use) -> Option<Along> {
        let t = u.rel.along.clone().or_else(|| u.scope.twin().cloned())?;
        self.bind_to_use(app, keys::ALONG_POINT, t.point, u);
        let toward = match t.toward {
            AlongBy::Line(l) => {
                self.bind_to_use(app, keys::LINE, l, u);
                AlongBy::Line(local(keys::LINE, u.at))
            }
            chart => chart,
        };
        Some(Along { point: local(keys::ALONG_POINT, u.at), toward, ..t })
    }

    /// The body walked once per entry of `walks` — as itself, for only what it makes, or as its derivative —
    /// under the use's path, and everything the application made stamped as the use's.  `dims`
    /// is where a dimension that is a parameter was given, by the parameter's name (`dims_at`).
    pub(super) fn apply(
        &mut self,
        u: &Use,
        app: Application,
        mut body: Vec<Stmt>,
        dims: &BTreeMap<String, Span>,
        walks: &[Pass],
        worded: Worded,
        depth: usize,
    ) {
        let mut made = self.applying(u, app, &mut body, dims, worded);
        for pass in walks {
            made.scope.pred.pass = pass.clone();
            let mut vals = Vals::over(made.scope.vals.clone());
            self.body(&body, &made.scope, &mut vals, &made.path, depth + 1);
        }
        self.applied(u, *made);
    }

    /// What the use `u`'s body is walked in, and what its statements are stamped with after.
    /// Never inlined (`Walk::body_opened`).
    #[inline(never)]
    fn applying(&mut self, u: &Use, app: Application, body: &mut [Stmt],
                dims: &BTreeMap<String, Span>, worded: Worded) -> Box<Applied> {
        // the statement every relation made reads as: the use's own, or — a use inside another's
        // expansion — the outermost one, stamped over this when that one's application ends
        // the sets its relations come through (#212): those the use was made through, where an
        // outer application made it, then this use's own
        let own = worded.sets.iter().map(|(_, n)| n.clone());
        let through: Vec<String> =
            u.rel.word.as_ref().map_or(Vec::new(), |w| w.through.clone()).into_iter().chain(own)
                .take(Worded::THROUGH).collect();
        let worded = u.rel.word.clone().unwrap_or(worded);
        // by their absolute names, as a set's point is (`puts_on`): a relation a word in the body
        // made is read in that word's scope, where the operands are its own
        let ops: Vec<Ref> = worded.ops.iter().enumerate().map(|(i, r)| {
            if keys::names_operand(&r.root.text) {
                return r.clone();
            }
            self.bind_to_use(&app, &keys::word_operand(i), r.clone(), u);
            local(format!("{}{}", app.prefix, keys::word_operand(i)), r.span)
        }).collect();
        let stamp = Worded { ops, ..worded };
        // a use in another set's body is part of what that set says of its point, which the document
        // names: the outer use's
        let used = match &u.rel.used {
            Some(outer) => Some((outer.clone(), app.from)),
            None => app.used.clone(),
        };
        let Application { prefix, mut scope, from, set, .. } = app;
        // what a word's body makes in a claim's block is the claim's witness (#460)
        scope.stamps.roles.witness = scope.stamps.roles.witness.or(u.rel.witness.map(|w| w.0));
        dims_at(body, dims, u.at);
        let mut path = u.path.to_vec();
        path.push(PathStep::Instance(u.st.id));
        self.apart_from_others();
        Box::new(Applied { prefix, scope, from, set, used, through, stamp, path })
    }

    /// Everything the application of `u` made stamped as the use's.
    #[inline(never)]
    fn applied(&mut self, u: &Use, made: Applied) {
        let Applied { prefix, from, set, used, through, stamp, .. } = made;
        // where the callout sits is the statement's: the relation it made, or the one of them that
        // states a dimension
        let relations: Vec<usize> = (from..self.out.len())
            .filter(|&i| matches!(self.out[i].0.kind, StmtKind::Relation(_)))
            .collect();
        let dimensioned: Vec<usize> = relations.iter().copied().filter(|&i| match &self.out[i].0.kind {
            StmtKind::Relation(r) => r.form.written().is_some_and(|w| w.args.iter().any(|a| {
                matches!(a, OpArg::Dim(..) | OpArg::Named(_, crate::syntax::Arg::Dim { .. }))
            })),
            _ => false,
        }).collect();
        let placed = match (relations.as_slice(), dimensioned.as_slice()) {
            ([one], _) | (_, [one]) => Some(*one),
            _ => None,
        };
        // what the body declares (by its key under the use's prefix, read by its last name): under
        // a claim it is made all the same, and the `coincident`
        // that places it is how it is made — stated, never claimed (#365)
        let made: std::collections::BTreeSet<String> = self.out.iter().skip(from)
            .filter_map(|(st, _, _)| match &st.kind {
                StmtKind::Decl(d) => Some(d.name.key().text.clone()),
                _ => None,
            })
            .collect();
        if !made.is_empty() {
            self.words.declaring.insert(prefix);
        }
        // — and a `fix` holding what it declares (§6.25, `std.measures`'s held axes)
        let own = |o: &Ref| o.path.is_empty()
            && made.iter().any(|m| m.rsplit('.').next() == Some(o.root.text.as_str()));
        let places = |r: &Relation| r.form.written().is_some_and(|w| {
            (w.word.text == "coincident" && w.rates.is_empty() || w.word.text == "fix")
                && w.ops.first().is_some_and(&own)
        });
        // the sets a statement came through (#212): the use's, then those an inner use stamped
        // — the first of them, which name a term (`regions::term_name`): every statement of a chain
        // of sets holding the whole of it would be as the square of its length (#1971)
        let through_all = |inner: Vec<String>| through.iter().cloned().chain(inner)
            .take(Worded::THROUGH).collect();
        // and where a use wrote what a word of it was given (`B` of `x cut B`), so that what is wrong
        // with it is said of what the use wrote (#1892)
        let (aliases, bound) = (&self.aliases, &self.words.use_aliases);
        let written = |r: &mut Ref, sc: &Scope| if r.path.is_empty() {
            if let Some(given) = given_a_word(aliases, bound, r, sc) {
                r.span = given.span;
            }
        };
        for (i, (st, p, sc)) in self.out.iter_mut().enumerate().skip(from) {
            // an energy the word states is the use's statement, as its relations are (#121), and
            // so is more of a body's set (#783 P3, `bore cut body` applied), so a body it refuses
            // or a cycle it closes is said where the word is written
            let whole = match &mut st.kind {
                // and an equation of integrals is claimed where its word's use is (§6.25)
                StmtKind::Measured(m) => {
                    m.through = through_all(std::mem::take(&mut m.through));
                    m.claim |= u.rel.claim;
                    // a report calls it by the use that stated it, the outermost's stamped last
                    let mut text = String::new();
                    let rel = StmtKind::Relation(Relation { claim: false, ..u.rel.clone() });
                    if crate::syntax::write_stmt_to(&mut text, &rel).is_ok() {
                        m.head = Some(text);
                    }
                    true
                }
                StmtKind::Minimize(_) => true,
                StmtKind::SolidRel(r) => {
                    r.span = u.st.span;
                    written(&mut r.what, sc);
                    written(&mut r.body, sc);
                    true
                }
                _ => false,
            };
            if whole {
                sc.pred.written.get_or_insert(st.id);
                st.id = u.st.id;
                st.span = u.st.span;
                *p = u.path.to_vec();
                continue;
            }
            let StmtKind::Relation(r) = &mut st.kind else { continue };
            // a set measured from states its point's equalities as bounds at their numbers, but
            // for a use of another set, whose own body is held when it is applied (#192)
            if sc.pred.held {
                if let Some(w) = r.form.written_mut().filter(|w| !super::sets::may_use(w)) {
                    w.held();
                }
            }
            sc.pred.written.get_or_insert(st.id);
            st.id = u.st.id;
            st.span = u.st.span;
            st.chained = u.st.chained;
            *p = u.path.to_vec();
            let inner = r.word.take().map_or(Vec::new(), |w| w.through);
            r.word = Some(Worded { through: through_all(inner), ..stamp.clone() });
            // in space, a set's body (§6.21), which no later stamp undoes
            r.space |= set;
            // a derivative of the set is the use's own (a tangency's); one a use in its body takes is
            // what the body says
            let its_own = r.along.is_some() && u.rel.used.is_none();
            if let Some((u, _)) = used.as_ref().filter(|(_, first)| i >= *first && !its_own) {
                r.used = Some(u.clone());
            }
            // — but in a claim's block (#460), where what the body makes is a witness and the
            // `coincident` placing it is the claim's like every other row
            let claimed = u.rel.claim && (u.rel.witness.is_some() || !places(r));
            // `foot in l`, what `l` is not known yet (#1922)
            let untold = claimed && !r.claim && u.rel.witness.is_none() && r.form.written()
                .is_some_and(|w| w.word.text == "inside"
                    && w.lowered == crate::syntax::Lowered::Set
                    && w.ops.first().is_some_and(&own));
            if let (true, Some(id)) = (untold, sc.pred.written) {
                self.words.placing.insert((id, sc.prefix().to_string()));
            }
            r.claim |= claimed;
            r.witness = r.witness.or(u.rel.witness);
            r.initially |= u.rel.initially;
            if placed == Some(i) {
                r.place = u.rel.place;
                r.place_span = u.rel.place_span;
            }
            if let Some(w) = r.form.written_mut() {
                w.word.span = u.at;
                w.span = u.st.span;
                for a in w.args.iter_mut() {
                    match a {
                        OpArg::Named(n, _) => n.span = u.at,
                        OpArg::Slot { key, .. } => key.span = u.at,
                        OpArg::Vector { key, span, .. } => {
                            *span = u.at;
                            if let Some(k) = key {
                                k.span = u.at;
                            }
                        }
                        OpArg::Bound { span, .. } => *span = u.at,
                        OpArg::Within { key, .. } | OpArg::Over { key, .. } => key.span = u.at,
                        OpArg::Ent(_) | OpArg::Dim(..) | OpArg::Some { .. } | OpArg::Through(_) => {}
                    }
                }
            }
        }
    }
}

/// A body's dimensions put where the use is, before their texts are worked out: one that is a
/// parameter at the argument it was given (`dims`, by name), so its callout reads the argument
/// and editing it edits the argument, and every other at an empty place before the word — the
/// number is drawn.
fn dims_at(body: &mut [Stmt], dims: &BTreeMap<String, Span>, at: Span) {
    let nowhere = Span::at(at.lo as usize);
    for st in body {
        let StmtKind::Relation(r) = &mut st.kind else { continue };
        let Some(w) = r.form.written_mut() else { continue };
        for (text, span) in super::words::texts_mut(w) {
            *span = dims.get(&crate::expr::bare(text)).copied().unwrap_or(nowhere);
        }
    }
}
