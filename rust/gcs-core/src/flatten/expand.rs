//! Source-order statement expansion, repetition, seed settling and emission.

use super::*;
use super::apply::Pass;
use super::sets::Made;
use crate::model::EntKind;
use std::ops::ControlFlow;

/// A chain a call gives one of its `path` formals: the argument's index, the argument as
/// written, and each link as a reference the call's scope reads, with its absolute name.
type ChainArgument = (usize, Ref, Vec<(Ref, String)>);

/// The numbers and the scope the document's own statements are walked with
/// (`Walk::split_at_preview`): its preview's, and the others' where those are fewer.
struct Split {
    preview: (Vals, Scope),
    beside: Option<(Vals, Scope)>,
}

/// What an instance's bodies are walked with (`Walk::instance_opened`).
struct Opened<'a> {
    comp: &'a Component,
    /// The scope its component's body is walked in, and the numbers and the path it is with.
    sc: Scope,
    vals: Vals,
    path: Vec<PathStep>,
    /// What a family's body makes without reading its point.
    own: Vec<Stmt>,
    /// The points of its own its call makes, and the scope they are made in where there are any.
    owned: Vec<Stmt>,
    at_call: Option<Scope>,
}

impl<'a> Walk<'a> {
    /// The view an enclosing instance is drawn `in`, put on one declaration its expansion
    /// makes (§6.7).  A curve is left alone — it is its expressions — and a declaration that
    /// already says which plane (a clause of its own, a block in the component) rides on the
    /// instance's frame as well (#383): `rewrite_decl` puts it on its path, where it resolves.
    /// A frame declared in the component takes the instance's as where it rides.
    pub(super) fn stamp_scope_plane(&mut self, d: &mut Decl, scope: &Scope) {
        d.annotations.roles = d.annotations.roles.union(scope.stamps.roles);
        // the instance's classes, over the declaration's own: what the assembly says of an
        // instance is the later and stronger word, so a phantom's centreline is a phantom's
        for c in &scope.stamps.class.0 {
            if !d.class.has(c) {
                d.class.0.push(c.clone());
            }
        }
        let Some(p) = &scope.stamps.plane else { return };
        if !d.kind.bears_points() && d.kind != crate::model::EntKind::Frame {
            return; // a curve is its expressions
        }
        d.membership.join(&p.plane, crate::syntax::Source::Instance);
    }

    /// Where a limit met at `at`, under the statements `path`, is said: there where that is the
    /// document's text, and at the document's own statement it was met under where it is a
    /// module's (#1971).
    pub(super) fn documents_own(&self, at: Span, path: &[PathStep]) -> Span {
        if self.prog.owns(at) {
            return at;
        }
        let own = |step: &PathStep| {
            let (PathStep::Instance(id) | PathStep::Copy { block: id, .. }) = *step;
            self.prog.stmt(id).map(|st| st.span).filter(|&at| self.prog.owns(at))
        };
        path.iter().rev().find_map(own).unwrap_or(at)
    }

    /// Walk one body, in source order.
    pub(super) fn body(
        &mut self,
        body: &[Stmt],
        scope: &Scope,
        vals: &mut Vals,
        path: &[PathStep],
        depth: usize,
    ) {
        if depth > MAX_DEPTH {
            if let Some(st) = body.first() {
                let at = self.documents_own(st.span, path);
                self.once(Code::E103, at, format!("nested more than {MAX_DEPTH} deep"));
                self.sets.cut = true;
            }
            return;
        }
        let opened = self.body_opened(body, scope, vals, depth);
        let scope = &*opened;
        let prefix = scope.prefix().to_string();
        let split = if depth == 0 { self.split_at_preview(scope, vals) } else { None };
        // what a frame with a value draws in its block, read where the value puts it (#398 B)
        let lowered = self.valued_blocks(body, scope);
        let body: &[Stmt] = lowered.as_deref().unwrap_or(body);
        self.directions_of(body, scope.prefix());
        // what the faces each statement reads are judged under is its own, or the body's
        let by = self.faces.judged.clone();
        // in source order, but for what a statement is walked over (P2)
        for st in self.walked_over(body, scope.module) {
            if depth == 0 {
                self.faces.at = st.span;
            }
            let (vals, scope) = match split.as_deref() {
                Some(s) if self.whole(scope, st.span) => (&s.preview.0, &s.preview.1),
                Some(Split { beside: Some(b), .. }) => (&b.0, &b.1),
                _ => (&*vals, scope),
            };
            self.faces.judged = by.clone();
            self.judge_under(st, scope, path);
            // a set's body walked again for a tangency states its relations' derivatives and
            // makes nothing a second time, and one walked for what it makes states nothing (§6.21)
            let relation = matches!(st.kind, StmtKind::Relation(_));
            match scope.pred.pass {
                Pass::Along(_) if !relation => continue,
                Pass::Made
                    if relation
                        || matches!(st.kind, StmtKind::ClaimOver(_) | StmtKind::Minimize(_)
                            | StmtKind::Measured(_) | StmtKind::ValueClaim(_)) =>
                {
                    continue
                }
                _ => {}
            }
            // said once, at the document's statement that expands to them (#625): every body
            // the walk is in stops here, and what is made of so much is no drawing
            if self.emitted() >= MAX_FLAT || self.overflowed {
                self.too_many(st);
                return;
            }
            match &st.kind {
                StmtKind::Decl(d) => {
                    if self.walk_declared(d, st, scope, vals, path, depth, &prefix).is_break() {
                        return;
                    }
                }
                StmtKind::Instance(inst) => {
                    if self.walk_instance(inst, st, scope, vals, path, depth).is_break() {
                        return;
                    }
                }
                StmtKind::Block(b) => self.walk_block(b, st, scope, vals, path, depth),
                // a constraint: its dimension is written in the component's own parameters, which
                // do not exist in the flat document, so they are worked out here
                // — and one written with a defined word is that word's body (§9.9)
                StmtKind::Relation(rel) => self.walk_relation(rel, st, scope, vals, path, depth),
                // a claim over an interval: its numbers and its relations' worked out as above
                StmtKind::ClaimOver(c) => self.walk_claim_over(c, st, scope, vals, path, depth),
                _ => self.walk_flat(st, scope, vals, path, &prefix),
            }
        }
        self.faces.judged = by;
    }

    /// What the document's own statements are walked with where it has a `preview` (§8.3 [0.416]):
    /// those of the preview read what its own components do not give, the others do not.
    #[inline(never)]
    fn split_at_preview(&self, scope: &Scope, vals: &Vals) -> Option<Box<Split>> {
        self.prog.preview?;
        let read = |vals: Vals, whole: bool| {
            let scope = Scope { whole, vals: std::rc::Rc::new(vals.clone()), ..scope.clone() };
            (vals, scope)
        };
        Some(Box::new(Split {
            preview: read(vals.with_own(), true),
            beside: vals.withholds_own().then(|| read(vals.without_own(), false)),
        }))
    }

    /// What `body` reads before any of its statements is walked: its names and its numbers, into
    /// `vals`, and the scope its statements are walked in.  Never inlined, as nothing is that a
    /// body's walk calls and that walks no body itself: definitions nest `MAX_DEPTH` deep on the
    /// stack, which is a megabyte in the wasm module (#1971), so each level holds only what it
    /// needs while the next is walked.
    #[inline(never)]
    fn body_opened(&mut self, body: &[Stmt], scope: &Scope, vals: &mut Vals, depth: usize)
        -> Box<Scope> {
        let prefix = scope.prefix().to_string();
        for st in body {
            let StmtKind::Group(g) = &st.kind else { continue };
            let name = &g.name.text;
            // (a definition's names hide its file's numbers)
            let conflicts = body.iter().any(|other| match &other.kind {
                StmtKind::Decl(d) => &d.name.key().text == name,
                StmtKind::Param(p) => &p.name.text == name,
                _ => false,
            }) || if scope.closed { vals.has_inside(name) } else { vals.contains_key(name) }
                || scope.groups.contains(name)
                || self.aliases.iter().any(|(key, _, _)| key == &format!("{prefix}{name}"));
            if conflicts {
                self.err(Code::E001, g.name.span, format!("`{name}` is declared twice"));
            }
        }
        // a named use's label is a name of the body like any other (§9.9, [0.149])
        for (k, st) in body.iter().enumerate() {
            let StmtKind::Relation(r) = &st.kind else { continue };
            let Some(label) = &r.name else { continue };
            let name = &label.text;
            let conflicts = body.iter().enumerate().any(|(j, other)| match &other.kind {
                StmtKind::Decl(d) => &d.name.key().text == name,
                StmtKind::Param(p) => &p.name.text == name,
                StmtKind::Group(g) => &g.name.text == name,
                StmtKind::Instance(i) => &i.name.text == name,
                StmtKind::Set(s) => &s.name.text == name,
                StmtKind::Faces(s) => &s.name.text == name,
                StmtKind::Relation(o) => j < k && o.name.as_ref().is_some_and(|n| &n.text == name),
                _ => false,
            }) || vals.contains_key(name);
            if conflicts {
                self.err(Code::E001, label.span, format!("`{name}` is declared twice"));
            }
        }
        // what the body names hides whatever is further out by its name, number or none (#1865)
        bind_names(body, vals);
        // the instances whose datums it reads from outside (#548), before any is walked
        self.read_outside(body, scope);
        for st in body {
            if let StmtKind::Instance(inst) = &st.kind {
                let name = format!("{prefix}{}", inst.name.text);
                self.names.insert(name.clone());
                if inst.annotations.private { self.keep_private(name.clone(), scope); }
                if let Ok(k) = self.prog.resolve_component(&inst.component.text, scope.module) {
                    self.keep_gives(&name, k);
                }
                self.group_names.insert(name);
                // what a call that is not made would have given is said at the call (#317)
                if self.is_void(inst, &prefix) {
                    vals.fail(inst.name.text.clone());
                }
            }
        }
        // the root's numbers are the file's: the params of every module the file `use`s come
        // first, so the file's own may read them under their modules' paths
        if depth == 0 {
            let uses: Vec<String> = self.prog.uses.iter().map(|u| u.name.clone()).collect();
            for (k, v) in self.used_params(&uses, body) {
                vals.or_insert(k, v);
            }
            // and those it imports bare, by their own names (§14.4 [0.48])
            for (k, v) in self.imported_params(None) {
                vals.or_insert(k, v);
            }
            self.unworked_in(None).into_iter().for_each(|n| vals.fail(n));
            for (k, v) in self.called_numbers(None, |_| None) {
                vals.or_insert(k, v);
            }
        }
        // every `param` of the body, whatever line it stands on — a body is a set (P2)
        self.params(body, vals, scope);
        // and every instance's numbers, by its name (`ball.r`), over the body's own
        self.instance_numbers(body, vals, scope);
        // and the file's own a function called in it reads where a nearer name hides them
        if depth == 0 {
            for (k, v) in self.called_numbers(None, |x| vals.get(x).cloned()) {
                vals.or_insert(k, v);
            }
            for (name, of, x) in self.prog.written.aliases(None) {
                if of.is_none() && vals.failed(x) {
                    vals.fail(name.to_string());
                }
            }
        }
        // Remember ambient numbers so accidental capture gets an explicit diagnostic.
        // and with them the numbers in force are complete for every statement of the body:
        // the enclosing ones the caller passed and the body's own — so that is the table each
        // statement is emitted with, which is what an index (`p[n - 1]`) is read against.  The
        // root's scope arrived with an empty one, and a top-level index could read a literal
        // and not a `param` (#45.2).
        let mine: Vec<String> = body.iter().filter_map(|st| match &st.kind {
            StmtKind::Group(g) => Some(g.name.text.clone()),
            _ => None,
        }).collect();
        let groups = if mine.is_empty() {
            scope.groups.clone()
        } else {
            std::rc::Rc::new(scope.groups.iter().cloned().chain(mine).collect())
        };
        let scope = Scope { vals: std::rc::Rc::new(vals.clone()), groups, ..scope.clone() };
        if depth == 0 {
            self.file_vals = scope.vals.clone();
        }
        Box::new(scope)
    }

    /// The statement the walk has made `MAX_FLAT` of by, said once.
    #[inline(never)]
    fn too_many(&mut self, st: &Stmt) {
        if self.overflowed {
            return;
        }
        self.overflowed = true;
        let at = self.faces.at;
        // where in a module the walk had got to (`modules::localize`'s words)
        let within = crate::modules::written_at(self.prog, st.span)
            .filter(|_| at != st.span)
            .map_or_else(String::new, |(_, w)| format!(", {w} reached"));
        // and, where it was expanding blocks over a solid's faces, what they ran
        // over and what to do (#994)
        let (from, todo) = match self.faces.tally.get(&at) {
            Some(t) => (format!(", from {}", t.said), format!(" — {FEWER_FACES}")),
            None => (String::new(), String::new()),
        };
        self.err(Code::E103, at, format!(
            "more than {MAX_FLAT} statements once expanded{within}{from}: the drawing \
             is cut short, and nothing of it is built{todo}"
        ));
    }

    /// A declaration in a body, whatever makes it — or the walk stopped.
    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    fn walk_declared(
        &mut self,
        d: &Decl,
        st: &Stmt,
        scope: &Scope,
        vals: &Vals,
        path: &[PathStep],
        depth: usize,
        prefix: &str,
    ) -> ControlFlow<()> {
        // a named thing mirrored ([0.238])
        if d.carried.as_ref().is_some_and(|c| c.word.text == crate::syntax::MIRRORED) {
            self.reflection_aside(d, st, scope, path, prefix);
            return ControlFlow::Continue(());
        }
        // a reading at an instant, every way it may be written out (#391 S2)
        if d.carried.is_some() {
            self.walk_reading_at(d, st, scope, vals, path, depth, prefix);
            return ControlFlow::Continue(());
        }
        // a set that says a face family is that family (#744)
        let family = self.family_said(d, scope);
        let d = family.as_ref().unwrap_or(d);
        // a face family's station is drawn, hidden, before the solid it makes
        if let Some(crate::syntax::Sweep::Family(f)) = &d.sweep {
            self.walk_family(f, st, scope, vals, path, depth)?;
        }
        self.walk_decl(d, st, scope, vals, path, prefix);
        ControlFlow::Continue(())
    }

    /// A statement whose walk walks no body: no declaration, call, block, relation or claim over
    /// an interval.
    #[inline(never)]
    fn walk_flat(&mut self, st: &Stmt, scope: &Scope, vals: &Vals, path: &[PathStep],
                 prefix: &str) {
        match &st.kind {
            StmtKind::Chain(chain) => self.walk_chain(chain, st, scope, path, prefix),
            StmtKind::Param(_) | StmtKind::Group(_) => {} // worked out above, before the walk
            // a claim over values: decided here, over the numbers in scope (#596)
            StmtKind::ValueClaim(c) => self.value_claim(c, st.id, vals, scope, prefix),
            // a set written in place: nothing drawn, its uses expanded once every name is
            // known (§6.21)
            StmtKind::Set(set) => {
                let abs = format!("{prefix}{}", set.name.text);
                self.names.insert(abs.clone());
                self.set_made(abs, &set.lit, scope, Made { st, path, outer: scope });
            }
            // a set of faces: nothing drawn, made once its solid's faces are named (#993)
            StmtKind::Faces(set) => {
                self.faces_met(set, format!("{prefix}{}", set.name.text), scope, path);
            }
            // an energy: each integrand with the scope's numbers written in (#121)
            StmtKind::Minimize(m) => self.walk_minimize(m, st, scope, vals, path),
            StmtKind::Least(_) => self.emit(st.kind.clone(), st, scope, path),
            // a bound on measurements: the scope's numbers written in, what it measures
            // resolved with the references (`rewrite`) (#183 F3, #190)
            StmtKind::Measured(m) => {
                let mut m2 = m.clone();
                // an equation of integrals is called as written (§6.25), before the numbers
                // are written in; a word's use renames it where the body is applied
                if m2.integrates() && m2.head.is_none() {
                    m2.head = Some(format!("{} {} {}", m.lhs.text(), m.cmp_text(),
                                           m.rhs.text()));
                }
                for text in m2.lhs.numbers_mut().into_iter().chain(m2.rhs.numbers_mut()) {
                    *text = super::values::substitute_in(text, vals, self.units, self.known());
                }
                self.emit(StmtKind::Measured(m2), st, scope, path);
            }
            // a load case (#510 P4): the scope's numbers written in, what it names resolved
            // with the references (`rewrite`), and nothing drawn
            StmtKind::Scenario(sc) => {
                let mut sc2 = sc.clone();
                for text in sc2.numbers_mut() {
                    *text = super::values::substitute_in(text, vals, self.units, self.known());
                }
                self.emit(StmtKind::Scenario(sc2), st, scope, path);
            }
            // a frame's members (#510 S0): named as a declaration is, the scope's numbers
            // written into its section, what it names resolved with the references
            // (`rewrite`), and nothing drawn
            StmtKind::Beam(b) => {
                let mut b2 = b.clone();
                for text in b2.numbers_mut() {
                    *text = super::values::substitute_in(text, vals, self.units, self.known());
                }
                let abs = format!("{prefix}{}", b.name.text);
                self.names.insert(abs.clone());
                b2.name.text = abs;
                self.emit(StmtKind::Beam(b2), st, scope, path);
            }
            // a gauge or an orientation: kept as written, resolved later
            other => self.emit(other.clone(), st, scope, path),
        }
    }

    /// **A reading at an instant** (#391 S2), `n := x at τ`: walked as each of what it may be — a
    /// frame carried, a solid placed, a point held — every statement tagged with which, and
    /// recorded with what it reads, for `settle_readings` to keep the one `x` is.
    #[allow(clippy::too_many_arguments)]
    fn walk_reading_at(
        &mut self,
        d: &Decl,
        st: &Stmt,
        scope: &Scope,
        vals: &Vals,
        path: &[PathStep],
        depth: usize,
        prefix: &str,
    ) {
        let c = d.carried.as_ref().expect("a reading at an instant");
        let k = self.readings.len();
        self.readings.push((c.source.clone(), scope.clone()));
        // a sheet read at an instant is its curve there, made once the readings are settled
        self.aside.sheet_reads.push(super::sheets::SheetRead {
            d: d.clone(), st: st.clone(), scope: scope.clone(), path: path.to_vec(),
            prefix: prefix.to_string(), k,
        });
        // a frame where what it reads is one (#524)
        let abs = format!("{prefix}{}", d.name.key().text);
        // (the world a frame with a value carries is one, though what it reads is a datum: #1866)
        let reads = (!super::keys::is_carried_world(&abs)).then(|| self.readings[k].clone());
        self.declare_frame(abs, reads, path);
        for (s, read) in super::carried::ways(st, d) {
            let sc = Scope { reading: Some((k, read)), ..scope.clone() };
            match &s.kind {
                StmtKind::Decl(x) => self.walk_decl(x, &s, &sc, vals, path, prefix),
                // a set's body walked for what it makes states nothing
                StmtKind::Relation(_) if matches!(scope.pred.pass, Pass::Made) => {}
                StmtKind::Relation(r) => self.walk_relation(r, &s, &sc, vals, path, depth),
                _ => unreachable!("a reading is written out as declarations and relations"),
            }
        }
    }

    /// **What each reading at an instant is** (#391 S2), once every name is known: the kind of
    /// what its source names — a solid, a point, or anything else a frame (a datum the standard
    /// library draws after the document is one) — and where the source is itself a reading,
    /// what that one turned out to be.  The other ways it was written out are dropped.
    pub(super) fn settle_readings(&mut self) {
        use super::carried::Read;
        if self.readings.is_empty() {
            return;
        }
        let alias = self.alias_table();
        let mut read: Vec<Option<Read>> = vec![None; self.readings.len()];
        // a source that is a reading waits for that one: round by round, until a round settles
        // nothing more
        loop {
            let mut settled = false;
            for k in 0..read.len() {
                if read[k].is_some() {
                    continue;
                }
                let (source, sc) = &self.readings[k];
                read[k] = match self.look(&alias).raw(source, sc) {
                    Some((abs, rest)) if rest.is_empty() => self.read_of(&abs, &read, &alias),
                    // a member of an instance's image not made yet, what its original is
                    Some((abs, rest)) => {
                        let full = std::iter::once(abs.clone()).chain(rest.iter().cloned())
                            .collect::<Vec<_>>().join(".");
                        match self.imaged_by(&full, &alias) {
                            Some(of) => self.read_of(&of, &read, &alias),
                            // a point of a line, an arc or a plane is one like another
                            None => Some(self.part_kind(&abs, &rest).map_or(Read::Frame, Read::of)),
                        }
                    }
                    _ => Some(Read::Frame),
                };
                settled |= read[k].is_some();
            }
            if !settled {
                break;
            }
        }
        // a reading of itself, or of a reading of itself, reads nothing: refused, and written out
        // no way at all
        let cyclic: Vec<Ref> = self.readings.iter().zip(&read)
            .filter(|(_, r)| r.is_none()).map(|((source, _), _)| source.clone()).collect();
        for source in cyclic {
            self.err(Code::E041, source.span, format!("`{}` is read at an instant of itself",
                                                       ref_text(&source)));
        }
        // what a way not kept was declared as names no solid
        for (st, _, sc) in self.out.iter() {
            let (StmtKind::Decl(d), Some((k, way))) = (&st.kind, sc.reading) else { continue };
            if way == Read::Solid && read[k] != Some(way) {
                self.solid_names.remove(&d.name.key().text);
            }
        }
        self.out.retain(|(_, _, sc)| match sc.reading {
            Some((k, way)) => read[k] == Some(way),
            None => true,
        });
        for (_, _, sc) in self.out.iter_mut() {
            sc.reading = None;
        }
        // each reading of a sheet, its curve there (`sheets`)
        let sources: Vec<Option<String>> = self.readings.iter().map(|(source, sc)|
            match self.look(&alias).raw(source, sc) {
                Some((abs, rest)) if rest.is_empty() => Some(abs),
                _ => None,
            }).collect();
        self.readings.clear();
        let held = self.held_on_rails(&alias);
        for r in std::mem::take(&mut self.aside.sheet_reads) {
            if read[r.k] != Some(Read::Sheet) {
                continue;
            }
            let Some(made) = sources[r.k].as_ref().and_then(|s| self.sheets.get(s)).cloned()
            else { continue };
            self.sheet_read(r, &made, &held, &alias);
        }
    }

    /// What a reading of the declaration named `abs` is: what its kind makes it, or, where that
    /// declaration is one way of writing out a reading, what that reading turned out to be —
    /// `None` while it is not yet known.  A name nothing in the walk declares is a frame's, but a
    /// given body's.
    fn read_of(&self, abs: &str, read: &[Option<super::carried::Read>],
               alias: &BTreeMap<String, String>) -> Option<super::carried::Read> {
        if self.sheets.contains_key(abs) {
            return Some(super::carried::Read::Sheet);
        }
        for (st, _, sc) in self.out.iter() {
            let StmtKind::Decl(d) = &st.kind else { continue };
            if d.name.key().text != abs {
                continue;
            }
            match sc.reading {
                None => return Some(super::carried::Read::of(d.kind)),
                Some((j, way)) => match read[j] {
                    Some(r) if r == way => return Some(r),
                    Some(_) => {}
                    None => return None,
                },
            }
        }
        // a given body (#993 stage 2), declared only once the walk is done, is a solid
        if self.standard.given.gives(abs) {
            return Some(super::carried::Read::Solid);
        }
        // an image waiting on a reading it is of ([0.310]), or a member of one, is what its
        // original is
        if let Some(of) = self.imaged_by(abs, alias) {
            return self.read_of(&of, read, alias);
        }
        // `std.origin`, a point, and the standard planes
        Some(self.part_kind(abs, &[]).map_or(super::carried::Read::Frame,
                                             super::carried::Read::of))
    }

    /// A named chain: its name made absolute under the scope, and stamped as its instances say.
    fn walk_chain(
        &mut self,
        chain: &crate::syntax::NamedChain,
        st: &Stmt,
        scope: &Scope,
        path: &[PathStep],
        prefix: &str,
    ) {
        let mut chain = chain.clone();
        let abs = format!("{prefix}{}", chain.name.key().text);
        self.names.insert(abs.clone());
        if chain.annotations.private { self.keep_private(abs.clone(), scope); }
        chain.annotations.roles = chain.annotations.roles.union(scope.stamps.roles);
        chain.name = chain.name.prefixed(abs, scope.block.copies);
        if scope.stamps.anonymous {
            chain.name = crate::syntax::DeclName::Key(chain.name.key().clone());
        }
        self.rails_seen.chains.insert(chain.name.key().text.clone(), (chain.clone(), scope.clone()));
        self.emit(StmtKind::Chain(chain), st, scope, path);
    }

    /// A declaration: its name made absolute, its numbers worked out in the scope, and the
    /// twins, the probe and the set its region makes beside it.
    #[inline(never)]
    pub(super) fn walk_decl(
        &mut self,
        d: &Decl,
        st: &Stmt,
        scope: &Scope,
        vals: &Vals,
        path: &[PathStep],
        prefix: &str,
    ) {
        let abs = format!("{prefix}{}", d.name.key().text);
        self.names.insert(abs.clone());
        // a path that comes round, which a panel's rail may name (#645)
        if d.kind == crate::model::EntKind::Circle || d.close.is_some() {
            self.rails_seen.closed.insert(abs.clone());
        }
        // a frame, whose own standard datums an instance standing in it reads (#542)
        if d.bare {
            self.declare_frame(abs.clone(), None, path);
        }
        if d.kind == crate::model::EntKind::Solid {
            self.solid_names.insert(abs.clone());
        }
        if d.annotations.private { self.keep_private(abs.clone(), scope); }
        // a spline through a chain's corners waits for every chain (#243 L7, `through`)
        if d.through.is_some() {
            self.aside.fits.push(super::through::Fit {
                d: d.clone(),
                st: st.clone(),
                scope: scope.clone(),
                path: path.to_vec(),
                prefix: prefix.to_string(),
            });
            return;
        }
        // a spline whose items may be curves waits for every curve (a sheet, `sheets`)
        if self.sheet_aside(d, st, scope, path, prefix) {
            return;
        }
        match d.kind {
            crate::model::EntKind::Spline => { self.spline_names.insert(abs.clone()); }
            crate::model::EntKind::Line | crate::model::EntKind::Arc
            | crate::model::EntKind::Circle => { self.edge_names.insert(abs.clone(), d.kind); }
            _ => {}
        }
        let mut d2 = d.clone();
        d2.name = d.name.prefixed(abs.clone(), scope.block.copies);
        if scope.stamps.anonymous {
            d2.name = crate::syntax::DeclName::Key(d2.name.key().clone());
        }
        // a computed point is made of expressions over the formals, which is a
        // thing a curve can be and a drawing cannot: nothing on the sheet holds a
        // point to a formula (§6.5)
        if let Some([(x, xs), (y, ys)]) = &d.computed {
            if self.sym.is_none() {
                let n = &d.name.key().text;
                self.err(
                    Code::E103,
                    d.name.span(),
                    format!(
                        "`{n}` is a computed point, so its component is drawn only \
                         as a curve: `e := trace(Component(…).{n} over u in (a, b))`"
                    ),
                );
                return;
            }
            d2.computed = Some([
                (self.subst_sym(x, vals, scope), *xs),
                (self.subst_sym(y, vals, scope), *ys),
            ]);
            self.emit(StmtKind::Decl(d2), st, scope, path);
            return;
        }
        if let Some(c) = d2.curve.as_mut() {
            // a point traced over a declared parameter with no interval of its own runs over the
            // parameter's (#391 S4), the one its body declares
            if c.domain.0.is_empty() {
                let swept = &c.swept.text;
                let Some(p) = self.parameter(swept, scope).cloned() else {
                    self.err(Code::E103, c.swept.span, format!("`{swept}` is no parameter \
                        declared here: a curve says the interval its formal runs over, `in (a, \
                        b)`, or runs over a declared `param {swept}: … over (a, b)`"));
                    return;
                };
                c.domain = (crate::syntax::num(p.from), crate::syntax::num(p.to));
            }
            // the interval is written over the parameters in scope, like a number
            let second = c.second.as_mut().map(|(_, d)| d);
            let ends = [&mut c.domain.0, &mut c.domain.1].into_iter()
                .chain(second.into_iter().flat_map(|d| [&mut d.0, &mut d.1]));
            c.ends.clear();
            for t in ends {
                match super::values::value_number(t, vals, self.units) {
                    Ok(v) => {
                        *t = crate::syntax::num(v.c);
                        c.ends.push(v);
                    }
                    Err(e) => self.err(super::values::code_of(&e), st.span, format!("`{t}`: {e}")),
                }
            }
            // an instance written in place is bound like any other and never
            // drawn: the curve is the only thing made of it (§6.5)
            if let CurveTarget::Anon(inst, point) = &c.target {
                // a number it runs is the curve's own, whatever else is called so where it is
                // written (a face family's is refused alike, `walk_family`)
                let runs = [Some(&c.swept), c.second.as_ref().map(|(n, _)| n)];
                for n in runs.into_iter().flatten() {
                    let read = inst.args.iter()
                        .find_map(|a| Some((a.span, reading(&a.value, &n.text)?)));
                    if let Some((span, value)) = read {
                        let (n, of) = (&n.text, &inst.component.text);
                        let m = format!("`{value}`: `{n}` runs over an interval, and what a call \
                            written in place gives is worked out once: write it inside `{of}`, \
                            over its own `{n}`, or, where another `{n}` is meant, give that one \
                            another name");
                        self.err(Code::E103, span, m);
                        return;
                    }
                }
                if let Some((_, _, _, key)) =
                    self.bind_instance(inst, scope, vals, false)
                {
                    if !self.gives_point(inst, point, scope) {
                        return;
                    }
                    c.of = Some(crate::syntax::CurveOf {
                        instance: key,
                        point: ref_text(point),
                    });
                }
            }
        }
        // a face family: its interval worked out, its running number named, and the face it
        // sweeps read under the instance `walk_family` drew (#243 L1)
        if let Some(crate::syntax::Sweep::Family(f)) = d2.sweep.as_mut() {
            let key = format!("{}{}", scope.prefix(), f.instance.name.text);
            // refused where the instance was walked: no solid
            let Some(swept) = self.held.formals.get(&key).cloned() else { return };
            let held = format!("{key}.{swept}");
            // over a chain, each leg's running number and the face it sweeps (#243 L4)
            let legs = self.held.chained.get(&key).cloned().unwrap_or_default();
            if !self.held.names.contains_key(&held) && legs.is_empty() {
                return;
            }
            // the declared parameter's interval (#398 B), which `walk_family` read
            if let Some(r) = self.parameter(&f.swept.text, scope) {
                f.domain = (crate::syntax::num(r.from), crate::syntax::num(r.to));
                f.swept.text = r.name.clone();
            }
            let instances: Vec<String> = if legs.is_empty() {
                vec![f.instance.name.text.clone()]
            } else {
                legs.iter().map(|(_, k)| format!("{}_{k}", f.instance.name.text)).collect()
            };
            f.held = Some(legs.first().map_or(held, |(h, _)| h.clone()));
            f.legs = legs;
            let faces = instances.into_iter().map(|text| {
                let mut face = f.face.clone();
                face.path.insert(0, crate::syntax::Seg::Field(face.root.clone()));
                face.root = Name { text, span: face.span };
                crate::syntax::Kid::Ref(face)
            }).collect();
            if let Some(slot) = d2.children.first_mut() {
                *slot = faces;
            }
        }
        // a set's boundary is a surface, and no solid's set however it is written (#1954)
        if self.solid_of_a_boundary(&d2, &abs, scope) {
            return;
        }
        // a region solid's set, read once (nothing below changes what it names); and a solid of
        // a set that says a sweep is that sweep (#737, #744, `said`): a family's instance, read
        // where it was bound, or a set written by hand, read here — and then no region's; a turn
        // off its face stays the region it is (#747, `off_its_face`)
        let mut set = self.region_set(&d2, scope);
        let mut home = None;
        if let Some((_, set, _)) = &set {
            self.sets.made_with(set, &abs);
        }
        if let Some((_, said_abs, _)) = &set {
            let of_set = said_abs.clone();
            let gathered = self.said_where_made(said_abs, 0);
            let mut about = None;
            let mut said = gathered.and_then(|(mut g, at)| {
                // a face turned under a frame is turned about the line the frame turns about
                if let Some(turn) = g.says.turn.as_mut().filter(|t| t.frame) {
                    about = Some(self.turning(turn, &at)?);
                }
                if !g.across.is_empty() {
                    self.squared(&mut g, &at)?;
                }
                Some((g.sweep()?, at))
            });
            // one a call in another scope made (`solid(q.w)`) is read where the call stands
            home = said.as_ref().map(|(_, at)| at).filter(|at| at.prefix() != scope.prefix()).cloned();
            said = said.filter(|(s, _)| {
                !self.off_its_face(&s.sweep, home.as_ref().map_or(vals, |at| &at.vals))
            });
            if let Some((mut said, _)) = said {
                if let Some(at) = &home {
                    self.said_elsewhere(&mut said, &d2.name.key().text, &d.name.key().text, at);
                }
                if let (Some((line, sc)), crate::syntax::Sweep::Revolve { axis, .. }) =
                    (about, &mut said.sweep)
                {
                    let text = super::keys::turn_line(&d.name.key().text);
                    axis.root.text = text;
                    axis.path.clear();
                    self.aliases.push((super::keys::turn_line(&d2.name.key().text), line, sc));
                }
                let super::said::Said { sweep, of, seen_from } = said;
                d2.sweep = Some(sweep);
                d2.children = vec![vec![Kid::Ref(of)]];
                d2.seen_from = seen_from;
                self.sets.swept.insert(abs.clone(), of_set);
                set = None;
            }
        }
        self.declared_interval(&mut d2, home.as_ref().unwrap_or(scope));
        self.settle_seeds(&mut d2, vals, scope, st.span);
        // and a solid's sweep, which is written in the same little language
        if let Some(sw) = d2.sweep.as_mut() {
            let (vals, scope) = home.as_ref().map_or((vals, scope), |at| (&*at.vals, at));
            for a in sw.args_mut() {
                self.settle_arg(a, vals, scope);
            }
        }
        if let Some(e) = d2.angular_span.as_mut() {
            self.settle_arg(&mut e.from, vals, scope);
            self.settle_arg(&mut e.to, vals, scope);
            for a in e.ease.iter_mut().flat_map(|x| x.args_mut()) {
                self.settle_arg(a, vals, scope);
            }
        }
        self.stamp_scope_plane(&mut d2, scope);
        // a copy's solid of a set that is one already a copy's solid is that solid (#415), and
        // any other makes its region of it
        if self.same_solid(&d2, &abs, set.as_ref(), scope) {
            return;
        }
        let twins = self.twins_of(&d2, &d.name.key().text);
        let set = set.map(|(set, _, _)| set);
        let region: Vec<_> = match self.region_of(&mut d2, &d.name.key().text, set) {
            Some(r) => vec![r],
            None => self.envelope_of(&mut d2, &d.name.key().text, scope),
        };
        self.emit(StmtKind::Decl(d2), st, scope, path);
        for twin in twins {
            self.emit(StmtKind::Decl(twin), st, scope, path);
        }
        // a region solid's probe, and its set applied to it; an envelope's or a meshing's
        for (probe, inside) in region {
            self.emit(StmtKind::Decl(probe), st, scope, path);
            self.emit(StmtKind::Relation(inside), st, scope, path);
        }
    }

    /// **A turn that starts off its face** (#747): a revolution's interval whose ends the number
    /// evaluator reads, neither of them nothing (`model::turn_between`'s reading).  It is no sweep
    /// of the evaluator's — whose turns start at the face — so it stays the set the region reads
    /// point by point.  Any other turn is written out with its ends as written, for the
    /// elaborator to read how far and which way (`program::solids::build`); an end that reads no
    /// number here is read there.  `said` writes both ends, a formal's default where the call
    /// gives none.
    fn off_its_face(&self, s: &crate::syntax::Sweep, vals: &Vals) -> bool {
        use crate::syntax::{Arg, Sweep};
        let Sweep::Revolve { from: Some(Arg::Dim { text: a, .. }),
                             to: Some(Arg::Dim { text: b, .. }), .. } = s else { return false };
        let v = |t: &str| value_of(t, vals, self.units).ok();
        let (Some(a), Some(b)) = (v(a), v(b)) else { return false };
        crate::model::turn_between(a, b).is_none() && (a, b) != (0.0, 0.0)
    }

    /// **A reading over a declared parameter reads its interval** (#391 S2): `over t`, with no
    /// `in (a, b)`, names a `param t: Angle over (a, b)` of the document, and its ends are that
    /// declaration's — the roll is an angle, so a parameter of another type is refused (a sweep's
    /// by the elaborator, since a face of the drawing swept over one is a face family, #398 B), as
    /// is a name no parameter is declared by where it stands (`parameter`).  What is read of the
    /// parameter after is by its absolute name, written in.
    fn declared_interval(&mut self, d: &mut Decl, scope: &Scope) {
        let (over, from, to, swept) = match (&mut d.sweep, &mut d.angular_span) {
            (Some(crate::syntax::Sweep::Swept { over, from, to, .. }), _) => {
                (over, from, to, true)
            }
            (_, Some(crate::syntax::AngularSpan { over: Some(over), from, to, .. })) => {
                (over, from, to, false)
            }
            _ => return,
        };
        if !over.declared {
            return;
        }
        let name = over.name.clone();
        let refused = format!("a reading over the roll states its interval, `over {0} in (a, \
                               b)`, or runs over a `param {0}: Angle over (a, b)`", name.text);
        let Some((dim, ends, abs)) = self.declared_ends(&name, scope, &refused) else { return };
        // a face of the drawing may be swept over a parameter of any kind (#398 B), a face
        // family: the elaborator, which knows what the tool is, refuses a solid swept so
        if dim != crate::units::Dim::ANGLE && !swept {
            let m = format!("`{}` is no angle: a reading over the roll runs over an angle",
                            name.text);
            self.err(Code::E103, name.span, m);
            return;
        }
        (*from, *to) = ends;
        over.name.text = abs;
    }

    /// **A declared parameter's interval as written** (#391 S2): its kind, its two ends as a
    /// dimension's text at `name`, for a reading or a claim that leaves them out, and its absolute
    /// name — or refused (E103, saying `otherwise`) where no such parameter is declared in the
    /// body `scope` is (`parameter`).
    fn declared_ends(&mut self, name: &Name, scope: &Scope, otherwise: &str)
        -> Option<(crate::units::Dim, (crate::syntax::Arg, crate::syntax::Arg), String)> {
        let Some(running) = self.parameter(&name.text, scope) else {
            let m = format!("`{}` names no parameter declared here: {otherwise}",
                            name.text);
            self.err(Code::E103, name.span, m);
            return None;
        };
        let end = |v: f64| crate::syntax::Arg::Dim {
            text: running.dim.number_text(v, self.units), span: name.span };
        Some((running.dim, (end(running.from), end(running.to)), running.name.clone()))
    }

    /// **A face family's station** (#243 L1): the instance written in place, drawn under a key
    /// the source cannot write (`#f12.`) with the running formal left unbound, so it is the free
    /// value `bind` makes of one (`#f12.s`) — and that value *held* (`Held`): the drawn station
    /// stands at the middle of the interval, the family solves it again at every other.  The
    /// interval is a declared parameter's (#398 B), `over s` naming `param s: Scalar over (a, b)`,
    /// and the formal that runs is the one the call gives it (`Tube(g, s: u)` over `u`), or else
    /// the one named as it.
    fn walk_family(
        &mut self,
        f: &crate::syntax::FamilySpec,
        st: &Stmt,
        scope: &Scope,
        vals: &Vals,
        path: &[PathStep],
        depth: usize,
    ) -> ControlFlow<()> {
        let inst = &f.instance;
        let comp = match self.prog.resolve_component(&inst.component.text, scope.module) {
            Ok(i) => &self.prog.components[i],
            Err(m) => {
                self.err(Code::E103, inst.component.span, m);
                return ControlFlow::Continue(());
            }
        };
        if !self.gives_point(inst, &f.face, scope) {
            return ControlFlow::Continue(());
        }
        let Some(running) = self.family_parameter(f, scope) else {
            return ControlFlow::Continue(());
        };
        let (param, cname) = (&f.swept.text, &inst.component.text);
        // the formal the call gives the parameter, or the one named as it
        let given = inst.args.iter().position(|a| match &a.value {
            crate::syntax::InstVal::Ref(r) => r.path.is_empty() && r.root.text == *param,
            crate::syntax::InstVal::Expr(t) => crate::expr::bare(t) == *param,
            _ => false,
        });
        let swept = match given {
            Some(i) => match &inst.args[i].label {
                Some(l) => l.text.clone(),
                None => comp.formals.get(i).map(|fo| fo.name.text.clone()).unwrap_or_default(),
            },
            None => param.clone(),
        };
        let Some(formal) = comp.formals.iter().find(|fo| fo.name.text == swept) else {
            self.err(Code::E103, f.swept.span, format!("`{cname}` has no formal `{swept}` to run \
                over `{param}`: give it one, `{cname}(…, s: {param})`"));
            return ControlFlow::Continue(());
        };
        if !matches!(formal.ty, Ty::Scalar | Ty::Length | Ty::Angle) {
            let m = format!("a face family runs a number, and `{swept}` is not one");
            self.err(Code::E103, f.swept.span, m);
            return ControlFlow::Continue(());
        }
        if formal.ty.dim() != running.dim {
            let m = format!("`{param}` is a {}, and `{cname}`'s `{swept}` a {}: a face family runs \
                             its formal over a parameter of its kind", running.dim.name(),
                            formal.ty.dim().name());
            self.err(Code::E103, f.swept.span, m);
            return ControlFlow::Continue(());
        }
        // what else the call gives the formal: it runs, so the call leaves it to the parameter
        let bound = inst.args.iter().enumerate().any(|(i, a)| Some(i) != given
            && a.label.as_ref().map_or_else(|| comp.formals.get(i).is_some_and(|fo|
                fo.name.text == swept), |l| l.text == swept));
        if bound {
            let m = format!("`{swept}` runs over `{param}`, so the call gives it nothing else");
            self.err(Code::E103, f.swept.span, m);
            return ControlFlow::Continue(());
        }
        // nor is it read in anything else the call gives, which is worked out once
        if let Some((a, value)) = inst.args.iter().enumerate()
            .find_map(|(i, a)| (Some(i) != given).then_some((a, reading(&a.value, param)?))) {
            let called = a.label.as_ref().map(|l| format!("`{}: {value}`", l.text))
                .unwrap_or_else(|| format!("`{value}`"));
            let m = format!("{called}: `{param}` runs over an interval, and what a call written in \
                place gives is worked out once: write it inside `{cname}`, over its own \
                `{swept}`, or name the station, `st := {cname}(…, {swept}: {param})`, and sweep \
                `st.{}`", ref_text(&f.face));
            self.err(Code::E103, a.span, m);
            return ControlFlow::Continue(());
        }
        let mut inst = inst.clone();
        if let Some(i) = given {
            // the arguments after it keep their formals, labelled, once it is taken off the call
            for (k, a) in inst.args.iter_mut().enumerate().skip(i + 1) {
                if a.label.is_none() {
                    a.label = comp.formals.get(k).map(|fo| Name { text: fo.name.text.clone(),
                                                                  span: a.span });
                }
            }
            inst.args.remove(i);
        }
        let (a, b) = (running.from, running.to);
        let key = format!("{}{}", scope.prefix(), inst.name.text);
        self.held.formals.insert(key, swept.clone());
        // a path given a named chain: one leg per link the interval reaches (#243 L4), every
        // chain the call gives run in step (L7)
        let chains = self.chain_arguments(comp, &inst, scope);
        if !chains.is_empty() {
            return self.walk_legs(f, &swept, &inst, chains, (a, b), formal.ty, st, scope, vals,
                                  path, depth);
        }
        let held = format!("{}{}.{swept}", scope.prefix(), inst.name.text);
        self.held.names.insert(held, (formal.ty.dim(), 0.5 * (a + b)));
        let call = FamilyCall { instance: inst.clone(), swept, dim: formal.ty.dim(), ends: (a, b),
                                st: st.clone(), scope: scope.clone(), vals: vals.clone(),
                                path: path.to_vec(), depth, link: None };
        self.held.calls.insert(format!("{}{}", scope.prefix(), inst.name.text), call);
        self.walk_instance(&inst, st, scope, vals, path, depth)
    }

    /// **One more station of a face family**, drawn under the name `name` beside the one it holds
    /// (#243): the call as written with its running formal given as `drawn` says.  An ordinary
    /// instance, so its rows are the component's; its absolute name, or the first thing refused in
    /// it, since what a family solves station by station — a law not linear in its number — a
    /// drawing's one solve does not read.  A rate it states along its number is kept, for the
    /// elaborator to say whether anything turns by it (`Expansion::stations_beside`).
    ///
    /// On a link of a chain (`FamilyCall::link`) the number is the leg's own, as the legs' are
    /// (`walk_legs`), and one it stands at is held there, so that a contact pinned to the formal
    /// reads the fraction of the link and a law the chain's number.
    pub(super) fn station(&mut self, call: &FamilyCall, name: &str, drawn: StationAt)
        -> Result<String, String> {
        use crate::syntax::{InstArg, InstVal};
        let FamilyCall { st, scope, vals, path, .. } = call;
        let mut inst = call.instance.clone();
        inst.name.text = name.to_string();
        let span = inst.name.span;
        let text = |v: f64| call.dim.number_text(v, self.units);
        let held = format!("{}{name}.{}", scope.prefix(), call.swept);
        let middle = 0.5 * (call.ends.0 + call.ends.1);
        let given = match drawn {
            StationAt::Free => Ok(InstVal::Hint(text(middle), span)),
            StationAt::At(v) if call.link.is_none() => Ok(InstVal::Expr(text(v))),
            StationAt::At(v) => Err(v),
            StationAt::Run => Err(middle),
        };
        if let Some(link) = &call.link {
            self.held.legs.insert(held.clone(), link.clone());
        }
        match given {
            Ok(value) => {
                let label = Some(Name { text: call.swept.clone(), span });
                inst.args.push(InstArg { label, value, span });
            }
            Err(v) => {
                self.held.names.insert(held.clone(), (call.dim, v));
            }
        }
        let (said, made) = (self.diagnostics.len(), self.out.len());
        let free = (drawn == StationAt::Free).then(|| held.clone());
        let outer = std::mem::replace(&mut self.held.beside, free);
        self.held.stands = matches!(drawn, StationAt::At(_)).then(|| held.clone());
        let _ = self.walk_instance(&inst, st, scope, vals, path, call.depth);
        (self.held.beside, self.held.stands) = (outer, None);
        match self.diagnostics.iter().skip(said).position(|d| d.severity() == crate::program::Severity::Error) {
            Some(k) => {
                let m = self.diagnostics[said + k].message.clone();
                self.diagnostics.truncate(said);
                drop(self.out.take_from(made));
                Err(m)
            }
            None => Ok(format!("{}{name}", scope.prefix())),
        }
    }

    /// **The parameter a face family runs over** (#398 B): `over s` names a `param s: … over (a,
    /// b)` declared in the body the family stands in (`parameter`).  Said and `None` where it
    /// names none.
    pub(super) fn family_parameter(&mut self, f: &crate::syntax::FamilySpec, scope: &Scope)
        -> Option<crate::model::Running> {
        let name = &f.swept;
        let declared = self.parameter(&name.text, scope).cloned();
        if declared.is_none() {
            let m = format!("`{0}` names no parameter declared here: a face family runs \
                             over one, `param {0}: Scalar over (a, b)`, and stands where it is \
                             declared", name.text);
            self.err(Code::E103, name.span, m);
        }
        declared
    }

    /// **A face family over a chain** (#243 L4, finding 6): the path formal given a named open
    /// chain, the station runs over it link by link — link `k` while `s` is in `(k, k + 1)` — as
    /// one family.  Each link the interval reaches is a **leg**: the instance drawn under its own
    /// key (`#f12_k`), the formal given that link, its own running number held at the middle of
    /// its part of the interval, and the family's formal read as `k` past it (`bind`), so a law
    /// in `s` reads the chain's `s` on every link; a contact pinned to `s` on the link reads the
    /// leg's own number, the fraction of that link's run (`settle_relation`).
    ///
    /// **Several chains run in step** (#243 L7): every `path` formal given a named open chain is
    /// given its link `k` on leg `k` — a guide and the rails of a loft through several sections,
    /// each a link a pair of neighbouring sections — so the chains must have as many links.
    #[allow(clippy::too_many_arguments)]
    fn walk_legs(
        &mut self,
        f: &crate::syntax::FamilySpec,
        swept: &str,
        inst: &crate::syntax::Instance,
        chains: Vec<ChainArgument>,
        (a, b): (f64, f64),
        ty: Ty,
        st: &Stmt,
        scope: &Scope,
        vals: &Vals,
        path: &[PathStep],
        depth: usize,
    ) -> ControlFlow<()> {
        let n = chains[0].2.len();
        if let Some((_, r, other)) = chains.iter().find(|(_, _, l)| l.len() != n) {
            let (first, m) = (ref_text(&chains[0].1), other.len());
            let m = format!("a face family runs the chains it is given in step, link by link, and \
                             `{}` has {m} link{} where `{first}` has {n}", ref_text(r),
                            if m == 1 { "" } else { "s" });
            self.err(Code::E080, r.span, m);
            return ControlFlow::Continue(());
        }
        if ty != Ty::Scalar {
            let m = format!("a face family over a chain runs `{swept}` link by link, from 0 to \
                             the chain's {n}: it is a `Scalar`");
            self.err(Code::E103, f.swept.span, m);
            return ControlFlow::Continue(());
        }
        if a < 0.0 || b > n as f64 {
            let m = format!("the chain has {n} link{}, so a family over it runs within (0, {n}): \
                             link `k` while `{swept}` is in (k, k + 1)",
                            if n == 1 { "" } else { "s" });
            self.err(Code::E080, st.span, m);
            return ControlFlow::Continue(());
        }
        let key = format!("{}{}", scope.prefix(), inst.name.text);
        let mut legs = Vec::new();
        for k in 0..n {
            let (lo, hi) = (a.max(k as f64), b.min(k as f64 + 1.0));
            if hi - lo <= 1e-12 * (b - a) {
                continue;
            }
            let mut leg = inst.clone();
            leg.name.text = format!("{}_{k}", inst.name.text);
            let mut abs = Vec::with_capacity(chains.len());
            for (at, _, links) in &chains {
                let (link, full) = links[k].clone();
                leg.args[*at].value = crate::syntax::InstVal::Ref(link);
                abs.push(full);
            }
            let held = format!("{}{}.{swept}", scope.prefix(), leg.name.text);
            self.held.names.insert(held.clone(), (ty.dim(), 0.5 * (lo + hi) - k as f64));
            self.held.legs.insert(held.clone(), (k as f64, abs.clone()));
            legs.push((held, k as f64));
            let call = FamilyCall { instance: leg.clone(), swept: swept.to_string(), dim: ty.dim(),
                                    ends: (lo - k as f64, hi - k as f64), st: st.clone(),
                                    scope: scope.clone(), vals: vals.clone(), path: path.to_vec(),
                                    depth, link: Some((k as f64, abs)) };
            self.held.calls.insert(format!("{}{}", scope.prefix(), leg.name.text), call);
            self.walk_instance(&leg, st, scope, vals, path, depth)?;
        }
        self.held.chained.insert(key, legs);
        ControlFlow::Continue(())
    }

    /// The named chains a call gives its `path` formals (#243 L4, L7): each argument's index, the
    /// argument as written, and each link as a reference the call's scope reads with its absolute
    /// name.  A closed chain is no path a family can run along, its ends meeting; said here, and
    /// then no chain is run.
    fn chain_arguments(
        &mut self,
        comp: &Component,
        inst: &crate::syntax::Instance,
        scope: &Scope,
    ) -> Vec<ChainArgument> {
        let mut out = Vec::new();
        for fo in comp.formals.iter().filter(|fo| fo.ty == Ty::Path) {
            match self.chain_argument(comp, inst, scope, fo) {
                Ok(Some(c)) => out.push(c),
                Ok(None) => {}
                Err(()) => return Vec::new(),
            }
        }
        out
    }

    /// The named chain a call gives the `path` formal `fo`, where it gives one, or `Err` where it
    /// is refused (said here).
    fn chain_argument(
        &mut self,
        comp: &Component,
        inst: &crate::syntax::Instance,
        scope: &Scope,
        fo: &crate::syntax::Formal,
    ) -> Result<Option<ChainArgument>, ()> {
        let Some(at) = super::bindings::arg_index(comp, inst, fo) else { return Ok(None) };
        let crate::syntax::InstVal::Ref(r) = &inst.args[at].value else { return Ok(None) };
        let alias = self.alias_table();
        let Some((chain, sc)) = self.chain_named(&alias, r, scope) else { return Ok(None) };
        if chain.closed {
            let m = format!("`{}` is a closed chain, and a face family along it would meet \
                             itself: run it over an open one", ref_text(r));
            self.err(Code::E080, r.span, m);
            return Err(());
        }
        let mut links = Vec::new();
        for l in &chain.links {
            let Some((full, local)) = self.link_read(&alias, l, &sc, scope) else {
                let m = format!("`{}`'s link `{}` is not one the call can name", ref_text(r),
                                ref_text(l));
                self.err(Code::E103, r.span, m);
                return Err(());
            };
            links.push((Ref::dotted(&local, r.span), full));
        }
        Ok(Some((at, r.clone(), links)))
    }

    /// The named chain `r` names in `scope`, as the walk has made it so far, and the scope it was
    /// written in.
    pub(super) fn chain_named(
        &self,
        alias: &dyn super::resolve::Aliases,
        r: &Ref,
        scope: &Scope,
    ) -> Option<(crate::syntax::NamedChain, Scope)> {
        let (abs, rest) = self.look(alias).find(r, scope)?;
        if !rest.is_empty() {
            return None;
        }
        self.out.iter().find_map(|(st, _, sc)| match &st.kind {
            StmtKind::Chain(c) if c.name.key().text == abs => Some((c.clone(), sc.clone())),
            _ => None,
        })
    }

    /// A chain's link `l`, written in `sc`: its absolute name, and the name `scope` reads it by.
    pub(super) fn link_read(
        &self,
        alias: &BTreeMap<String, String>,
        l: &Ref,
        sc: &Scope,
        scope: &Scope,
    ) -> Option<(String, String)> {
        let (t, rest) = self.look(alias).find(l, sc)?;
        let full = std::iter::once(t).chain(rest).collect::<Vec<_>>().join(".");
        let local = scope.prefixes.iter()
            .find_map(|p| full.strip_prefix(p.as_str()).filter(|n| !n.is_empty()))?.to_string();
        Some((full, local))
    }

    /// An instance: its arguments bound and its component's body walked under its prefix — or
    /// the walk stopped, past the instances' cap.
    fn walk_instance(
        &mut self,
        inst: &crate::syntax::Instance,
        st: &Stmt,
        scope: &Scope,
        vals: &Vals,
        path: &[PathStep],
        depth: usize,
    ) -> ControlFlow<()> {
        let Some(mut made) = self.instance_opened(inst, st, scope, vals, path, depth)? else {
            return ControlFlow::Continue(());
        };
        let Opened { comp, sc, at_call, vals: sub_vals, path: instance_path, own, owned } =
            &mut *made;
        if let Some(at_call) = at_call {
            self.body(owned, at_call, sub_vals, path, depth + 1);
        }
        // a development (#645): laid by the core, its body read and not walked
        if !self.walk_development(comp, inst, st, scope, sc, sub_vals, instance_path, depth + 1) {
            self.body(&comp.body, sc, sub_vals, instance_path, depth + 1);
        }
        if !own.is_empty() {
            self.body(own, sc, sub_vals, instance_path, depth + 1);
        }
        self.given_numbers(comp, sub_vals, sc);
        self.instantiating.pop();
        ControlFlow::Continue(())
    }

    /// What an instance's bodies are walked with, its arguments bound: `None` for one whose body
    /// is not walked.
    #[inline(never)]
    fn instance_opened(
        &mut self,
        inst: &crate::syntax::Instance,
        st: &Stmt,
        scope: &Scope,
        vals: &Vals,
        path: &[PathStep],
        depth: usize,
    ) -> ControlFlow<(), Option<Box<Opened<'a>>>> {
        // a body of nothing but calls emits no statement, so the statements' cap
        // never stops a recursion branching at every level: the instances have one
        if self.instances.len() >= MAX_FLAT {
            self.once(Code::E103, st.span, format!("more than {MAX_FLAT} instances once expanded"));
            return ControlFlow::Break(());
        }
        let Some((comp, sub_vals, sides, key)) =
            self.bind_instance(inst, scope, vals, true)
        else {
            return ControlFlow::Continue(None);
        };
        let unread = self.unread_formals(comp, &key);
        // given no group where it takes one: said at the argument, and nothing of it made (#317)
        if self.is_void(inst, scope.prefix()) {
            return ControlFlow::Continue(None);
        }
        // a mirrored call (#578): what it makes, read from outside, is its image — but for one in
        // a ring, or in another mirrored body, whose turn or reflection an image is not composed
        // with yet
        if let Some(m) = &inst.mirror {
            let within = self.standard.mirrored.iter()
                .find(|p| scope.prefixes.iter().any(|q| q.starts_with(p.as_str()))).cloned();
            let why = match (&scope.block.ring, within) {
                (Some(_), _) => Some("in a `ring`, whose turn an image is not composed with yet: \
                                      mirror the ring's instance outside it".to_string()),
                (None, Some(p)) => Some(format!("in the body of `{}`, which is mirrored itself, \
                    and an image is not reflected again yet", p.trim_end_matches('.'))),
                (None, None) => None,
            };
            match why {
                Some(why) => {
                    let name = &inst.name.text;
                    self.once(Code::E112, m.span, format!("`{name}` is mirrored {why}"));
                    if let Some(info) = self.instances.last_mut().filter(|i| i.prefix == key) {
                        info.mirror = None;
                    }
                }
                None => {
                    self.standard.mirrored.insert(key.clone());
                }
            }
        }
        // the instance's own `in`, or the one already in force around it — both at once
        // nest (#383): the one around it is ridden on, as are the instance's further blocks
        let mut rides = scope.stamps.rides.clone();
        let here = |plane: &Ref| InPlane::at(plane, scope);
        let in_plane = match (inst.membership.plane(), &scope.stamps.plane) {
            // written here, in this scope: it resolves against these prefixes
            (Some(p), outer) => {
                rides.extend(outer.iter().cloned());
                rides.extend(inst.membership.rides().iter().map(here));
                Some(here(p))
            }
            (None, q) => q.clone(),
        };
        // read from outside as a frame (#548), it stands in its own, which rides the one around
        // its call
        let own = self.own_frame(comp, inst, st, scope, path);
        let in_plane = match own.clone() {
            Some(own) => {
                rides.extend(in_plane);
                Some(own)
            }
            None => in_plane,
        };
        // a symmetric family's instance given what one before it was given, in another order it
        // allows, is that one (#415): a name for it, and nothing made again
        let stamps = Stamps {
            roles: scope.stamps.roles.union(inst.annotations.roles),
            plane: in_plane,
            rides,
            class: {
                let mut c = scope.stamps.class.clone();
                c.0.extend(inst.class.0.iter().cloned());
                c
            },
            anonymous: scope.stamps.anonymous || inst.name.text.starts_with('#'),
        };
        // it stands in the frame its call stands in (#524): every `in` around the call, and
        // where there is none its parent's — the world, at the root, or in a block of frames with
        // a value the world as they carry it (#1866), inside what stands around the block
        let mut stands: Vec<InPlane> = match (&scope.stands, inst.membership.stands()) {
            (None, []) => stamps.rides.iter().chain(&stamps.plane).cloned().collect(),
            (around, worlds) => {
                let around = around.as_ref().map_or_else(
                    || scope.stamps.rides.iter().chain(&scope.stamps.plane).cloned().collect(),
                    |s| s.to_vec());
                around.into_iter().chain(worlds.iter().map(here))
                    .chain(inst.membership.path().map(here)).collect()
            }
        };
        stands.extend(own);
        let carried = stands.iter()
            .any(|ip| super::keys::is_carried_world(&ip.plane.root.text));
        if !carried && self.same_instance(comp, &key, &sub_vals, &sides, &stamps) {
            return ControlFlow::Continue(None);
        }
        // the call's numbers over the constants of the file the component is written in (#461),
        // its other numbers out of reach as the caller's are
        let (constants, unknowns) = self.file_numbers(comp.module);
        let forbidden = Outside { around: scope.vals.clone(), file: self.file_vals.clone(), unknowns };
        // (a number of what it is handed, which that does not give, is none of its own either, §8.3)
        let handed: Vec<_> = super::members::handed(comp, inst).into_iter()
            .map(|(there, r)| (there, crate::syntax::ref_text(r))).collect();
        let kept = vals.kept(&inst.name.text, &handed);
        let mut sub_vals = sub_vals;
        kept.iter().for_each(|(name, _)| { sub_vals.remove(name); });
        let mut sub_vals = Vals::over_with(constants, sub_vals);
        for (name, why) in kept {
            let shape = comp.formals.iter().find(|f| name.split('.').next() == Some(&f.name.text))
                .and_then(|f| Some((f.name.text.as_str(), self.formal_shape(comp, f)?)));
            match shape {
                // (one the interface asks for is said at the argument)
                Some((formal, shape)) if shape.asks_number(formal, &name) => sub_vals.fail(name),
                // (and one it does not is none of the formal's, whatever it was given)
                Some((formal, shape)) => {
                    let why = shape.undeclared(formal, &name).unwrap_or(why);
                    sub_vals.withhold(name, why, false)
                }
                None => sub_vals.withhold(name, why, false),
            }
        }
        // (each formal hides the file's name, whatever it is given, #1865)
        comp.formals.iter().for_each(|f| sub_vals.bind(&f.name.text));
        // and a number the call did not give, said at the call, is no unknown of the body (#1854)
        unread.into_iter().for_each(|f| sub_vals.fail(f));
        let given = std::rc::Rc::new(sub_vals.clone());
        let sc = Scope {
            owner: key.clone(),
            access: scope.access.clone(),
            found: false,
            whole: false,
            typed: scope.typed.clone(),
            prefixes: vec![key],
            closed: true,
            forbidden,
            groups: std::rc::Rc::new(comp.formals.iter().filter(|f| matches!(f.ty, Ty::Group | Ty::Set)).map(|f| f.name.text.clone()).collect()),
            vals: given.clone(),
            // the sides this instance was given, and no others: a component reads a
            // side by the name of its own formal, as it reads every other argument
            sides: std::rc::Rc::new(sides),
            // and its body's calls name components from the file it was written in
            module: comp.module,
            block: InBlock {
                cyc: None,
                // a ring's copy reaches into the instances written in it
                ring: scope.block.ring.clone(),
                copies: scope.block.copies,
            },
            stamps,
            pred: PredWalk { pass: Pass::Itself, written: None, held: false },
            reading: None,
            stands: Some(std::rc::Rc::new(stands)),
        };
        // a component reached again while it is still being expanded recurses
        // (§8), ended by a `when` over its numbers: given the numbers it was given
        // there, every choice comes out the same and nothing ends it, so that, and
        // nesting past the cap, is E003, said once at the call closing the cycle
        let same = self.instantiating.iter()
            .rposition(|(c, given)| std::ptr::eq(*c, comp) && given.own() == sub_vals.own());
        let deep = depth + 1 >= MAX_DEPTH
            && self.instantiating.iter().any(|(c, _)| std::ptr::eq(*c, comp));
        if same.is_some() || deep {
            let name = |c: &Component| c.name.as_ref().map_or(String::new(), |n| n.text.clone());
            let message = match same {
                None => format!("`{}` instantiates itself more than {MAX_DEPTH} deep: \
                                 its `when` does not end it soon enough", name(comp)),
                Some(k) => {
                    let mut through: Vec<String> = Vec::new();
                    for (c, _) in &self.instantiating[k + 1..] {
                        let n = format!("`{}`", name(c));
                        if !std::ptr::eq(*c, comp) && !through.contains(&n) {
                            through.push(n);
                        }
                    }
                    let through = match through.is_empty() {
                        true => String::new(),
                        false => format!(" through {}", through.join(", ")),
                    };
                    format!("`{}` instantiates itself{through} with the numbers it was \
                             given, so nothing ends it: a `when` over a number each \
                             call changes does", name(comp))
                }
            };
            self.once(Code::E003, st.span, message);
            return ControlFlow::Continue(None);
        }
        let mut instance_path = path.to_vec();
        instance_path.push(PathStep::Instance(st.id));
        // the last bound is this one: nothing since `bind_instance` pushed another
        if let Some(info) = self.instances.last_mut().filter(|i| i.prefix == sc.owner) {
            info.path = instance_path.clone();
        }
        self.bodies.insert(sc.owner.clone(), sc.clone());
        self.instantiating.push((comp, given));
        // an instance of a family of sets is the set, its formals bound (§6.21) —
        // and what its body makes without reading its point is the instance's,
        // made once here (F3)
        let own = match &comp.set {
            Some(lit) => {
                let name = sc.prefix().trim_end_matches('.').to_string();
                // a family whose body says a sweep, its formals the call's arguments (#737)
                if let StmtKind::Instance(inst) = &st.kind {
                    let reads = |text: &str, span: Span| self.said_number(text, span, &sc);
                    let bind = super::said::binding(comp, inst);
                    let alias = super::resolve::Lazy::new(self);
                    let made = |r: &Ref| self.said_of(r, scope, &alias, 0);
                    let by = super::said::Reader { prog: self.prog, module: comp.module, made: &made };
                    let says = by.gather(lit, &bind, &reads, 0);
                    drop(alias);
                    // (one placed in a frame names that frame's datums, not its caller's)
                    let placed = inst.membership.path().next().is_some()
                        || !inst.membership.stands().is_empty();
                    if let Some(s) = says.filter(|s| !placed || s.across.is_empty()) {
                        self.said.insert(name.clone(), (s, scope.clone()));
                    }
                }
                let (own, lit) = super::sets::instance_part(lit);
                let made = Made { st, path, outer: scope };
                self.set_made(name, &lit, &sc, made);
                own
            }
            None => Vec::new(),
        };
        // a point formal drawn in a plane and left out is the instance's own point there, made
        // by the call (§5 [0.95]) — in its formal's plane, whatever plane the instance is in
        let owned = self.owned_points(comp, inst, st, vals);
        let at_call = (!owned.is_empty()).then(|| {
            let mut at_call = sc.clone();
            at_call.stamps.plane = None;
            at_call
        });
        ControlFlow::Continue(Some(Box::new(Opened {
            comp, sc, at_call, vals: sub_vals, path: instance_path, own, owned,
        })))
    }

    /// A block: a `when` made or not, or a block of copies.
    fn walk_block(
        &mut self,
        b: &Block,
        st: &Stmt,
        scope: &Scope,
        vals: &Vals,
        path: &[PathStep],
        depth: usize,
    ) {
        if b.kind != BlockKind::When {
            return self.walk_copies(b, st, scope, vals, path, depth);
        }
        // made once in this scope, or not at all (#210): no copy, no prefix, so what
        // it declares is named as if written beside it, and the numbers it defines
        // are its own — in a frame of its own over the numbers around it, which it shares (#405)
        if self.when_holds(b, scope, vals) {
            let mut sub = Vals::over(scope.vals.clone());
            self.body(&b.body, scope, &mut sub, path, depth + 1);
        }
    }

    /// Whether the `when` `b` is made, why not being said where its condition is no condition.
    #[inline(never)]
    fn when_holds(&mut self, b: &Block, scope: &Scope, vals: &Vals) -> bool {
        if let Some(m) = self.asks_faces(b, scope) {
            self.once(Code::E100, b.head, m);
            return false;
        }
        if self.sym.is_none()
            && crate::expr::parse_condition_in(&b.count, self.units)
                .is_ok_and(|c| !c.measures().is_empty() && !c.names_geometry())
        {
            // one that measures the solved drawing (#1056) is what the elaborator read of it:
            // none yet, not made
            return match self.measured_count(b, vals, scope) {
                Ok(n) => n > 0,
                Err((code, m)) => {
                    self.once(code, b.head, m);
                    false
                }
            };
        }
        // (one of a trace reads names the drawing has none of)
        if self.sym.is_none() {
            let missing = self.misnamed(&[&b.count], vals, scope, None, false);
            if let Some((.., (code, why))) = missing {
                self.once(code, b.head, format!("`{}`: {why}", b.count));
                return false;
            }
        }
        let over = Overs::default();
        let names = Asked::new(self, scope, None, &over, true);
        let truth = super::values::decided_all(&[&b.count], vals, scope, self.units, &names);
        drop(names);
        match truth {
            Ok(held) => held.iter().all(super::Truth::value),
            Err((code, m)) => {
                // what it may have drawn is not there to read, for a reason said already
                if super::values::is_unworked(&m) {
                    self.undecided(&b.body, scope.prefix());
                }
                self.once(code, b.head, m);
                false
            }
        }
    }

    /// A block of copies: one over a chain set aside until the chain is found, or its copies.
    #[inline(never)]
    fn walk_copies(
        &mut self,
        b: &Block,
        st: &Stmt,
        scope: &Scope,
        vals: &Vals,
        path: &[PathStep],
        depth: usize,
    ) {
        // a copy per item of a list, named or written in place (§12.10): the items are numbers
        // in force here, or names whose aliases resolve with every other, so the block is
        // expanded where it stands
        let list = match self.list_of(b, vals) {
            Some(Ok((var, items))) => {
                if self.declares(b, var) {
                    return;
                }
                Some((var, items))
            }
            Some(Err((span, m))) => {
                self.err(Code::E103, span, m);
                return;
            }
            None => None,
        };
        if list.is_none() && b.over.is_some() {
            // how many is the chain's, and the chain may be a name no walk has
            // reached yet (a forward reference, or one inside an instance written
            // further down): expanded once every name is known, where the block
            // itself stands in the output until then
            self.aside.blocks.push(Pending {
                st: st.clone(),
                scope: scope.clone(),
                path: path.to_vec(),
                depth,
                at: self.faces.at,
                by: self.faces.judged.clone(),
            });
            self.out.push((st.clone(), path.to_vec(), scope.clone()));
            return;
        }
        let n = match &list {
            Some((_, items)) => items.len(),
            // a count that measures the solved drawing (#1056) is what the elaborator read of it:
            // none yet, no copy
            None if self.sym.is_none()
                && crate::expr::measurement_in(&b.count, self.units).is_some() =>
            {
                match self.measured_count(b, vals, scope) {
                    Ok(n) => n,
                    Err((code, m)) => return self.once(code, b.span, m),
                }
            }
            // a count is a whole number: a computed one (`360deg / 15deg`) may carry
            // the arithmetic's last bit, but 2.5 is not rounded to anything (#115)
            None => match super::values::value_dim(&b.count, vals, self.units).and_then(plain) {
                Ok(v) if v.is_finite() && v >= 0.0
                    && (v - v.round()).abs() <= 1e-9 * v.max(1.0) => v.round() as usize,
                Ok(v) => {
                    self.err(
                        Code::E103,
                        b.span,
                        format!("`{}` is {v}, which is not a count", b.count),
                    );
                    return;
                }
                Err(e) => {
                    self.err(super::values::code_of(&e), b.span, format!("`{}`: {e}", b.count));
                    return;
                }
            },
        };
        // a round at the body's end gives up the first link's entry in every copy, and a
        // `repeat`'s first copy is entered by nothing (#576)
        if let Some(j) = b.joint.as_ref().filter(|j| j.round && !b.kind.wraps()) {
            self.err(Code::E040, j.span, "a round at the end of a `repeat`'s body would round \
                a corner its first copy does not have: round the corners inside the body, or \
                close the copies in a `cycle` or a `ring`");
            return;
        }
        // a list of names (#882): each copy's name an alias to its item, as a walk's is to its
        // link, read in the scope the list is written in
        let (links, items) = match &list {
            Some((var, super::lists::Items::Names(names))) => {
                self.listed.extend(names.iter().map(|r| ((*r).clone(), scope.clone())));
                let links: Vec<super::Link> = names.iter()
                    .map(|r| super::Link::Edge((*r).clone(), scope.clone()))
                    .collect();
                (Some((*var, links)), None)
            }
            Some((var, super::lists::Items::Values(items))) => {
                (None, Some((*var, items.as_slice())))
            }
            None => (None, None),
        };
        let edges: Vec<(&Name, &[super::Link])> =
            links.iter().map(|(v, l)| (*v, l.as_slice())).collect();
        self.copies(b, st, scope, path, depth, n, &edges, items);
    }

    /// The names a `when` not decided would have declared beside it, where its condition reads what
    /// did not work out: a statement naming one says nothing more (`check_aliases`, #1854).
    fn undecided(&mut self, body: &[Stmt], prefix: &str) {
        for st in body {
            if let Some(n) = st.kind.bound_name() {
                self.checks.unworked.insert(format!("{prefix}{}", n.text));
            }
            if let StmtKind::Block(b) = &st.kind {
                if b.kind == BlockKind::When {
                    self.undecided(&b.body, prefix);
                }
            }
        }
    }

    /// **How many copies a block whose head measures the solved drawing makes** (#1056), a `when`
    /// one or none: what the
    /// elaborator read (`Named::counts`), or none until it has, the block recorded for it to read
    /// (`Counted`).
    fn measured_count(&mut self, b: &Block, vals: &Vals, scope: &Scope) -> super::Count {
        let key = format!("{}@{}", scope.prefix(), b.span.lo);
        let made = self.counts.get(&key).cloned().transpose()?;
        let when = b.kind == BlockKind::When;
        let (head, env) = super::values::measured_head(&b.count, when, vals, scope, self.units)?;
        if !self.counted.iter().any(|c| c.key == key) {
            self.counted.push(super::Counted {
                key,
                text: b.count.clone(),
                span: if when { b.head } else { b.span },
                prefixes: scope.prefixes.iter().rev().cloned().collect(),
                head,
                env,
                made,
            });
        }
        Ok(made.unwrap_or(0))
    }

    /// Whether the body declares what each copy calls its edge or its item, which would hide it:
    /// said, E001.
    pub(super) fn declares(&mut self, b: &Block, var: &Name) -> bool {
        let hidden =
            b.body.iter().any(|st| st.kind.bound_name().is_some_and(|n| n.text == var.text));
        if hidden {
            self.err(Code::E001, var.span, format!("`{}` is declared twice", var.text));
        }
        hidden
    }

    /// A relation: a defined word's body applied, or its numbers worked out in the scope and
    /// stated — as its derivative where a tangency walks the body.
    fn walk_relation(
        &mut self,
        rel: &crate::syntax::Relation,
        st: &Stmt,
        scope: &Scope,
        vals: &Vals,
        path: &[PathStep],
        depth: usize,
    ) {
        // a corner between two named elements is threaded once every declaration is walked (#35)
        if rel.form.written().is_some_and(|w| w.word.text == crate::syntax::MARKER) {
            self.emit(StmtKind::Relation(rel.clone()), st, scope, path);
            return;
        }
        // a step is the ordinates and levels it is short for, stated where it stands (#330)
        if self.walk_step(rel, st, scope, vals, path) {
            return;
        }
        // a word a file defines is its body, applied where the statement stands
        if !self.apply_word(st, rel, path, scope, depth) {
            self.state_relation(rel, st, scope, vals, path);
        }
    }

    /// A relation in a word of the language's, its numbers worked out in the scope and stated.
    #[inline(never)]
    fn state_relation(&mut self, rel: &crate::syntax::Relation, st: &Stmt, scope: &Scope,
                      vals: &Vals, path: &[PathStep]) {
        // only a defined word's body makes anything a name could stand for
        if let Some(n) = &rel.name {
            let word = rel.form.written().map_or("this relation", |w| w.word.text.as_str());
            self.err(Code::E001, n.span, format!(
                "`{}` names what a word's body makes, and `{word}` makes nothing: name a use of a \
                 word a file defines (`rim := a round(r: 3mm) b`), or write the relation bare",
                n.text));
            return;
        }
        let Some(mut r2) = self.settle_relation(rel, vals, scope) else { return };
        // a contact over an interval (#645): the incidence, and — no set's body, where it would
        // make a region of what bounds where on the ruling — where along it, a bound, stated after
        // the contact whose place a curve's reads (#109)
        let within = self.within(&mut r2).filter(|_| scope.twin().is_none());
        let bounded = within.map(|(key, cmp, lo, hi)| {
            let mut bounded = r2.clone();
            if let Some(w) = bounded.form.written_mut() {
                w.to_within(key, cmp, lo, hi);
            }
            bounded
        });
        // which side a line touches a round on at its own end (#904 B6), stated after the tangency
        let turned = self.turned(&mut r2);
        if let Some(twin) = scope.twin() {
            // a claim, a gauge and a bound state no row, so they have no
            // derivative
            // — `inside` or `outside` a plane among the bounds, lowered later
            let (gauge, bound) = match r2.form.written() {
                Some(w) => (crate::constraints::gauge_op(&w.word.text).is_some(),
                            w.states_bound()),
                None => (false, false),
            };
            if r2.claim || gauge || bound {
                return;
            }
            r2.along = Some(twin.clone());
        }
        let turned = turned.filter(|_| scope.twin().is_none());
        self.emit(StmtKind::Relation(r2), st, scope, path);
        for more in bounded.into_iter().chain(turned) {
            self.emit(StmtKind::Relation(more), st, scope, path);
        }
    }

    /// **Which side a line touches a round on, at its own end** (#904 B6): `l tangent(at: p1, side:
    /// left) c` is `l tangent(at: p1) c`, the one row, and `ccw(l.p1, l.p2, c.center)` (from `l.p2`
    /// to `l.p1` for the right), the orientation it leaves open — so `side:` is taken out of the
    /// relation and stated so.  Beside no end of the line's own it is the row's, as it was.  A
    /// claim states no orientation, and is refused one.
    fn turned(&mut self, r2: &mut crate::syntax::Relation) -> Option<crate::syntax::Relation> {
        use crate::syntax::{Arg, OpArg, Seg};
        let claim = r2.claim;
        let w = r2.form.written_mut().filter(|w| w.word.text == "tangent" && w.ops.len() == 2)?;
        let word = |a: &OpArg, key: &str| match a {
            OpArg::Named(n, Arg::Word(x)) if n.text == key => Some(x.clone()),
            _ => None,
        };
        w.args.iter().find_map(|a| word(a, "at")).filter(|e| e == "p1" || e == "p2")?;
        let (k, ends) = w.args.iter().enumerate().find_map(|(k, a)| {
            match word(a, "side")?.as_str() {
                "left" => Some((k, ["p1", "p2"])),
                "right" => Some((k, ["p2", "p1"])),
                _ => None,
            }
        })?;
        let OpArg::Named(key, _) = w.args.remove(k) else { unreachable!("`side:` is named") };
        if claim {
            self.err(Code::E040, key.span, "a claim is of a relation, and beside `at:` `side:` \
                chooses a root: claim `tangent(side: …)`, the side with no end named".to_string());
            return None;
        }
        let part = |r: &Ref, f: &str| {
            let mut r = r.clone();
            r.path.push(Seg::Field(Name { text: f.to_string(), span: r.span }));
            OpArg::Ent(r)
        };
        let points = vec![part(&w.ops[0], ends[0]), part(&w.ops[0], ends[1]),
                          part(&w.ops[1], "center")];
        let mut out = super::sets::relation(("ccw", key.span), crate::constraints::Fixity::Call,
                                            Vec::new(), points, w.span);
        out.class = r2.class.clone();
        Some(out)
    }

    /// A contact over an interval's interval taken out of the relation (#645), leaving its
    /// incidence: the slot, its low end and its high end — `None` where it states none, or
    /// (said) one over a slot other than a contact's `t`.
    fn within(&mut self, r2: &mut crate::syntax::Relation)
        -> Option<(crate::syntax::Name, crate::syntax::Cmp, (String, Span),
                   Option<(String, Span)>)> {
        let w = r2.form.written_mut()?;
        let k = w.args.iter().position(|a| matches!(a, crate::syntax::OpArg::Within { .. }))?;
        let crate::syntax::OpArg::Within { key, cmp, lo, hi } = w.args.remove(k) else { return None };
        if key.text != "t" || w.word.text != "coincident" {
            let m = format!("an interval is of a contact's place, `p in(t in (0, 1)) \
                             line(m, n)`: `{}` is no contact's `t`", key.text);
            self.err(Code::E040, key.span, m);
            return None;
        }
        // the contact, whose place the bound beside it says: of an arc, no other (#1922)
        w.lowered = crate::syntax::Lowered::No;
        Some((key, cmp, lo, hi))
    }

    /// An energy: each integrand with the scope's numbers written in (#121).
    fn walk_minimize(
        &mut self,
        m: &crate::syntax::Minimize,
        st: &Stmt,
        scope: &Scope,
        vals: &Vals,
        path: &[PathStep],
    ) {
        let mut m2 = m.clone();
        let mut ok = true;
        for t in &mut m2.terms {
            match super::values::settle_integrand(t, vals, self.units) {
                Ok(text) => t.body = text,
                Err(e) => {
                    self.err(Code::E101, t.body_span, e);
                    ok = false;
                }
            }
        }
        if ok {
            self.emit(StmtKind::Minimize(m2), st, scope, path);
        }
    }

    /// A claim over an interval: its numbers and its relations' worked out as a lone relation's.
    fn walk_claim_over(
        &mut self,
        c: &crate::syntax::ClaimOver,
        st: &Stmt,
        scope: &Scope,
        vals: &Vals,
        path: &[PathStep],
        depth: usize,
    ) {
        let mut c2 = c.clone();
        // over a stretch of a declared parameter, the one the body it stands in declares
        if let Some(p) = self.parameter(&crate::syntax::ref_text(&c.formal), scope) {
            c2.formal = Ref::dotted(&p.name, c.formal.span);
        }
        // over a declared parameter's whole interval (#633): its ends written in, as a reading
        // over it has them (`declared_interval`)
        if c.declared {
            let name = Name { text: crate::syntax::ref_text(&c.formal), span: c.formal.span };
            let refused = match c.claimed {
                true => format!("a swept claim states its interval, `claim every {0} in (a, \
                                 b): …`, or runs over a `param {0}: Angle over (a, b)`",
                                name.text),
                false => format!("limits hold over a parameter the drawing declares, `param {}: \
                                  Angle over (a, b)`", name.text),
            };
            let Some((_, ends, _)) = self.declared_ends(&name, scope, &refused) else { return };
            (c2.from, c2.to) = ends;
        }
        for a in [&mut c2.from, &mut c2.to] { self.settle_arg(a, vals, scope); }
        if !c.claimed {
            self.walk_limits(&c2, scope, vals, path, depth);
            return;
        }
        let mut body = Vec::with_capacity(c.body.len());
        for inner in &c.body {
            if let StmtKind::ValueClaim(v) = &inner.kind {
                c2.measured.extend(self.swept_measurement(v, vals, scope));
                continue;
            }
            let StmtKind::Relation(rel) = &inner.kind else {
                body.push((inner.clone(), None));
                continue;
            };
            // a word's relations are claimed as the statement is, each read where its word is
            let from = self.out.len();
            if self.apply_word(inner, rel, path, scope, depth) {
                for (made, at, own) in self.out.take_from(from).into_held().map(|b| *b) {
                    match made.kind {
                        StmtKind::Relation(_) => body.push((made, Some((at, own)))),
                        _ => self.once(Code::E103, inner.span, "a word in a swept claim \
                            states relations, and declares nothing"),
                    }
                }
                continue;
            }
            let Some(r2) = self.settle_relation(rel, vals, scope) else { continue };
            body.push((Stmt { kind: StmtKind::Relation(r2), ..inner.clone() }, None));
        }
        // a bound over a declared parameter is the limit `every t: …` states, claimed (§9.8)
        let limits = self.parameter(&crate::syntax::ref_text(&c2.formal), scope).is_some();
        let over = limits.then(|| Box::new(c2.stretch()));
        let any = !body.is_empty();
        let mut rest = Vec::with_capacity(body.len());
        for (made, own) in body {
            let (at, sc) = own.as_ref().map_or((path, scope), |(p, s)| (p.as_slice(), s));
            let kind = match (&made.kind, &over) {
                (StmtKind::Relation(r), Some(over)) if r.form.bound().is_some() => {
                    StmtKind::Relation(crate::syntax::Relation {
                        claim: true, over: Some(over.clone()), ..r.clone()
                    })
                }
                // a parameter is called alike in every scope, so the claim is made in the word's
                (_, Some(_)) if own.is_some() => StmtKind::ClaimOver(crate::syntax::ClaimOver {
                    body: vec![made.clone()], measured: Vec::new(), ..c2.clone()
                }),
                _ => {
                    rest.push(made);
                    continue;
                }
            };
            self.emit(kind, &made, sc, at);
        }
        if any && rest.is_empty() && c2.measured.is_empty() {
            return;
        }
        c2.body = rest;
        self.emit(StmtKind::ClaimOver(c2), st, scope, path);
    }

    /// **`every t: …`, limits all along a parameter** (#74): each statement of the body walked
    /// where the block stands, as any relation is, and what it makes a limit over the stretch.
    /// Each MUST be a bound: an equation at every instant is no limit, and nothing is declared.
    fn walk_limits(
        &mut self,
        c: &crate::syntax::ClaimOver,
        scope: &Scope,
        vals: &Vals,
        path: &[PathStep],
        depth: usize,
    ) {
        let over = c.stretch();
        let name = crate::syntax::ref_text(&c.formal);
        for st in &c.body {
            let from = self.out.len();
            match &st.kind {
                StmtKind::Relation(rel) if !rel.claim => {
                    self.walk_relation(rel, st, scope, vals, path, depth);
                }
                _ => {}
            }
            let states = |st: &Stmt| matches!(&st.kind, StmtKind::Relation(r)
                if r.form.written().is_some_and(|w| w.states_bound()));
            let made = from..self.out.len();
            if made.is_empty() || !made.clone().all(|k| states(&self.out[k].0)) {
                self.out.take_from(from);
                self.once(Code::E040, st.span, format!(
                    "`every {name}: …` holds limits, each a bound on a distance or an angle \
                     (`m distance(>= 3mm) g`), which the drawing's free numbers move to meet; \
                     this is none: `claim every {name}: …` judges what the drawing comes to"));
                continue;
            }
            for k in made {
                if let StmtKind::Relation(r) = &mut self.out[k].0.kind {
                    r.over = Some(Box::new(over.clone()));
                }
            }
        }
    }

    /// A number in a `fix`, held to what it is whoever says it, so a word handing its own on (`f
    /// turns(2mm) l`) is refused (E103).
    fn fixed_number(&mut self, key: &crate::syntax::Name, arg: &mut crate::syntax::Arg,
                    vals: &Vals) {
        let (text, span) = match arg {
            crate::syntax::Arg::SeedExpr { text, span, .. } => (text, span),
            crate::syntax::Arg::Seed { value, dim, whose, .. } if whose.is_some() => {
                let a = Aff::kept(*value, *dim, whose.take());
                match crate::program::member_takes(&key.text, &a) {
                    Ok(v) => *value = v.c,
                    Err(e) => self.err(Code::E103, key.span, e),
                }
                return;
            }
            _ => return,
        };
        // a text that does not work out is said where it settles
        let Ok(a) = super::values::value_aff(text, vals, self.units) else { return };
        match crate::program::member_takes(&key.text, &a) {
            // a plain number a length of a file in another unit, said as the length it is
            Ok(v) if a.free.is_none() && v.c != a.c => *text = v.text(v.c, self.units),
            Ok(_) => {}
            Err(e) => self.err(Code::E103, *span, e),
        }
    }

    /// A relation's numbers worked out against the parameters in scope, in either of its
    /// representations, and the enclosing instances' classes stamped over its own.
    pub(super) fn settle_relation(&mut self, rel: &crate::syntax::Relation, vals: &Vals, scope: &Scope)
        -> Option<crate::syntax::Relation> {
        let mut r2 = rel.clone();
        self.held.on_leg = self.leg_named(&r2, scope);
        if let Some(w) = r2.form.written_mut() {
            let fix = w.word.text == "fix";
            if fix {
                for a in w.args.iter_mut() {
                    super::lists::whole_vector(a, vals);
                }
            }
            if fix {
                for (key, arg) in w.slots_mut() {
                    self.fixed_number(&key, arg, vals);
                }
            }
            for a in w.args.iter_mut() {
                match a {
                    crate::syntax::OpArg::Slot { arg, .. } => {
                        self.settle_arg(arg, vals, scope)
                    }
                    crate::syntax::OpArg::Vector { parts, .. } => {
                        for arg in parts {
                            self.settle_arg(arg, vals, scope)
                        }
                    }
                    crate::syntax::OpArg::Named(_, arg) => self.settle_arg(arg, vals, scope),
                    crate::syntax::OpArg::Dim(text, span) => {
                        self.settle_dim(text, *span, vals, scope)
                    }
                    crate::syntax::OpArg::Bound { hi, grow, .. } => {
                        for (text, span) in hi.iter_mut().chain(grow.iter_mut()) {
                            self.settle_dim(text, *span, vals, scope)
                        }
                    }
                    crate::syntax::OpArg::Within { lo, hi, .. } => {
                        for (text, span) in std::iter::once(lo).chain(hi) {
                            self.settle_dim(text, *span, vals, scope)
                        }
                    }
                    crate::syntax::OpArg::Over { ends, .. } => {
                        for (text, span) in ends.iter_mut().flatten() {
                            self.settle_dim(text, *span, vals, scope)
                        }
                    }
                    crate::syntax::OpArg::Through(through) => {
                        for (text, span) in through {
                            self.settle_dim(text, *span, vals, scope)
                        }
                    }
                    // a binder's point and where it ranges are names, settled where they stand
                    crate::syntax::OpArg::Some { .. } | crate::syntax::OpArg::Ent(_) => {}
                }
            }
        }
        for a in r2.form.canonical_args_mut().iter_mut().flatten() {
            self.settle_arg(a, vals, scope);
        }
        self.held.on_leg = None;
        // **a rate is read along a formal its body runs over** (#339 D2, D3): kept, the formal
        // named as the running number it is given; not a row at a drawn instance's home, so not
        // stated there
        if let Some(w) = r2.form.written_mut() {
            let mut stated = true;
            for rate in w.rates.iter_mut() {
                match self.rate_over(&rate.over.text, vals) {
                    // a name no formal is in scope is the slot of the contact holding the point
                    // (#365), which the elaborator finds
                    Ok(Some(text)) if text.is_empty() => rate.slot = true,
                    Ok(Some(text)) => rate.over.text = text,
                    Ok(None) => stated = false,
                    Err((code, m)) => {
                        self.err(code, rate.over.span, m);
                        stated = false;
                    }
                }
            }
            if !stated {
                return None;
            }
        }
        // the enclosing instances' classes, over the statement's own: a ghosted part's
        // dimensions are the ghost's (`display: geometry`) as its lines are
        for c in &scope.stamps.class.0 {
            if !r2.class.has(c) {
                r2.class.0.push(c.clone());
            }
        }
        Some(r2)
    }

    /// The running number `rate(x over s)`'s formal `s` is given (#339 D2, D3): `None` where it
    /// is given a number, the home of a drawn instance.  A face family's running number, or a
    /// multiple of it, is its own; where a component is expanded to be traced (`sym`) a formal
    /// handed on as itself (`Drag(…, u: u)`) is the formal it was handed, which the trace runs
    /// over.  A name nothing in scope is, outside a trace, is the slot of the contact holding the
    /// rate's point (#365): `Some("")`, found by the elaborator, which refuses it where no contact
    /// owns one.  Anything else is no number running, and refused.
    fn rate_over(&self, s: &str, vals: &Vals)
        -> Result<Option<String>, (Code, String)> {
        let Some(a) = vals.get(s) else {
            if self.sym.is_none() && self.held.names.get(s).is_none() {
                return Ok(Some(String::new()));
            }
            return Err((Code::E040, format!("`{s}` is no formal here: a rate runs over a formal \
                the body is given its running number in, `rate(x over s)`")));
        };
        match &a.free {
            None => Ok(None),
            Some(u) if self.held.stands.as_ref() == Some(u) => Ok(None),
            Some(u) if self.held.names.contains_key(u) && a.m != 0.0 => Ok(Some(u.clone())),
            Some(u) if self.sym.is_some() && a.m == 1.0 && a.c == 0.0 => Ok(Some(u.clone())),
            Some(u) if self.sym.is_some() => Err((Code::E103, format!("`{s}` is given an \
                expression in `{u}`, and a rate is read along a formal handed on as itself: give \
                the component `{s}: {u}`"))),
            Some(u) if self.held.beside.as_ref() == Some(u) && a.m != 0.0 => Ok(Some(u.clone())),
            Some(_) => Err((Code::E040, format!("`{s}` is an unknown of the drawing: a rate runs \
                along a face family's running number, `sweep(I(…).f over s)`, or a \
                traced body's formal"))),
        }
    }

    /// The leg of a family over a chain whose link relation `r`, written in a leg's station,
    /// names among its operands (#243 L4) — a link of any chain the leg runs (L7): that leg's
    /// running number and the link's index.
    fn leg_named(&self, r: &crate::syntax::Relation, scope: &Scope) -> Option<(String, f64)> {
        if self.held.legs.is_empty() {
            return None;
        }
        let w = r.form.written()?;
        let prefix = scope.prefix();
        let (held, (k, links)) = self.held.legs.iter().find(|(h, _)| {
            prefix.starts_with(&crate::model::station_prefix(h))
        })?;
        let alias = self.alias_table();
        w.ops.iter().any(|op| self.look(&alias).find(op, scope).is_some_and(|(t, rest)| {
            links.contains(&std::iter::once(t).chain(rest).collect::<Vec<_>>().join("."))
        })).then(|| (held.clone(), *k))
    }

    /// A seed written as an expression is worked out here, against the parameters in scope,
    /// and is a number from now on.
    fn settle_seeds(
        &mut self,
        d: &mut Decl,
        vals: &Vals,
        scope: &Scope,
        span: Span,
    ) {
        for (at, m) in self.seed_texts(d, vals, scope, span) {
            self.err(Code::E103, at, m);
        }
    }

    /// `settle_seeds`, the mistakes it finds handed back to be said.
    fn seed_texts(&self, d: &mut Decl, vals: &Vals, scope: &Scope, span: Span) -> Vec<(Span, String)> {
        // An unbound numeric formal is a solver unknown, but a hint still needs a
        // starting value. Read it only in hints — where the unknown's own seed says it starts
        // (`lean: hint(20deg)`), else at zero; constraints keep the symbolic value. Traced
        // components retain their parameterized seeds.  A face family's running number is read
        // where its station is drawn, and so is a formal kept as text over one (`r: 10mm - 5mm *
        // s^2`, `Held::texts`), whose scope may hold no unknown of its own (#388).
        let (seeded, home);
        let vals: &dyn Table = if self.sym.is_none()
            && (vals.any_unknown() || !self.held.names.is_empty())
        {
            seeded = Seeded { vals, unknowns: &self.unknowns, held: &self.held.names };
            &seeded
        } else {
            vals
        };
        // a declared parameter a part's body never names, brought in by a formal's text
        // (`lift: max(rb, dn * cos(t / 2) + rn)`), is read where the drawing stands
        let vals: &dyn Table = if self.sym.is_none() && !self.parameters.is_empty() {
            home = Home { vals, held: &self.held.names, parameters: &self.parameters };
            &home
        } else {
            vals
        };
        // a text a later reader works out, the numbers in force written in: a kept text first, and
        // then the running number that one reads
        let written = |t: &str| {
            let t = self.subst_sym(t, vals, scope);
            match self.sym {
                Some(_) => t,
                None => super::values::substitute_in(&t, vals, self.units, self.known()),
            }
        };
        let mut faults = Vec::new();
        // a rational spline's weights: numbers over this scope's values, dimensionless
        for w in d.weights.iter_mut().flatten() {
            let Some(t) = w.text.take() else { continue };
            let t = self.subst_sym(&t, vals, scope);
            match super::values::value_aff(&t, vals, self.units) {
                Ok(a) if a.number().is_some() && a.dim.is_scalar() => w.value = a.c,
                Ok(_) => faults.push((w.span, format!("a weight is a plain number, and `{t}` is not"))),
                Err(e) => faults.push((w.span, format!("`{t}`: {e}"))),
            }
        }
        // one seed's text settled into `seed`, or kept, or a mistake to say, `of` the member it is
        let mut settle = |text: &mut Option<String>, seed: &mut f64, of: &str| {
            let Some(t) = text.take() else { return };
            match self.settle_seed(t, text, vals, scope, of) {
                Ok(Some(v)) => *seed = v,
                Ok(None) => {}
                Err(m) => faults.push((span, m)),
            }
        };
        for (i, (text, seed)) in d.seed_text.iter_mut().zip(d.seed.iter_mut()).enumerate() {
            settle(text, seed, d.kind.members().get(i).copied().unwrap_or(""));
        }
        // a seed in a child slot — `line l(hint((w / 2, 0)), …)` — is the same clause one
        // level down, and is written over the same parameters
        for kid in d.children.iter_mut().flatten() {
            let crate::syntax::Kid::Hint(ks) = kid else { continue };
            let members = if ks.axis { EntKind::Axis } else { EntKind::Point }.members();
            for ((text, seed), of) in ks.text.iter_mut().zip(ks.v.iter_mut()).zip(members) {
                settle(text, seed, of);
            }
            // how far a direction read off geometry is turned: a number over the parameters in
            // scope, read by the build as a place's `turn:` is
            if let Some((b, _)) = ks.dir.as_mut().and_then(|d| d.turn.as_mut()) {
                *b = written(b);
            }
        }
        for (b, _) in d.seed_at.iter_mut().flat_map(|a| a.texts_mut()) {
            // a place's numbers are texts over the parameters in scope, read later — by the
            // trace compile off its variable table, or by the build off the geometry's seeds —
            // so the numbers in force are written in and the rest is left for that reader
            *b = written(b);
        }
        faults
    }

    /// One seed's text, settled over the parameters in scope: the number it comes to, or —
    /// where it cannot come to one here — the text kept in `keep` for a later reader.
    ///
    /// Two readers keep a text.  A trace block's compile reads a variable of the curve or a
    /// formal's coordinate off its own table.  And on the sheet a seed may **read geometry**
    /// (`hint((k.center.x + k.r, pin.y))`): the value read is that scalar's own *seed*,
    /// which is a fact about the built drawing and not about this scope, so `program::build`
    /// works it out once every declaration has one (§6.4).  Any other failure is the error it
    /// always was.
    fn settle_seed(
        &self,
        t: String,
        keep: &mut Option<String>,
        vals: &dyn Table,
        scope: &Scope,
        of: &str,
    ) -> Result<Option<f64>, String> {
        let t = self.subst_sym(&t, vals, scope);
        match super::values::value_stated(&t, vals, self.units) {
            Ok(v) => {
                let v = crate::program::member_takes(of, &v).map_err(|e| format!("`{t}`: {e}"))?;
                Ok(Some(v.c))
            }
            Err(_) if self.sym.is_some() => {
                *keep = Some(t);
                Ok(None)
            }
            // a number that did not work out, said where it is: the seed starts where one
            // unwritten does, and nothing more is said (#317)
            Err(e) if super::values::is_unworked(&e) => Ok(None),
            Err(_) if expr::parse_in(&t, self.units)
                .is_ok_and(|p| p.body.deps().iter().any(|n| vals.failed(n))) => Ok(None),
            // the numbers in force written in, so what the build reads is geometry and nothing
            // of this scope's
            Err(_) if reads_geometry(&t, self.units) => {
                *keep = Some(super::values::substitute_in(&t, vals, self.units, self.known()));
                Ok(None)
            }
            Err(e) => Err(format!("`{t}`: {e}")),
        }
    }

    /// The copies of one block: `n` of them, each its body under the block's prefix, with the
    /// trailing joint stated between neighbours.  Where the block runs over a chain, `edges`
    /// holds each copy's edge — the link as the chain wrote it and the scope it was written in —
    /// and copy `k` gets an alias `<block>#<id>.<k>.<var>` for it, which is how `e` is found
    /// through the copy's prefix like any name, and passed on to an instance as any alias is.
    /// Where it runs over a list, `items` holds each copy's item, whose numbers copy `k` reads
    /// under the name it calls it by (`h`, `h.x`), as it reads its index.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn copies(
        &mut self,
        b: &Block,
        st: &Stmt,
        scope: &Scope,
        path: &[PathStep],
        depth: usize,
        n: usize,
        edges: &[(&Name, &[Link])],
        items: Option<(&Name, &[super::lists::Item])>,
    ) {
        // a block's index and its edge or item binder are names of each copy, and one over a name
        // the enclosing scope already has would read two ways in one body (E002): said once per
        // block
        let binders = b.binder.iter().chain(edges.iter().map(|(v, _)| *v))
            .chain(items.map(|(v, _)| v));
        for name in binders {
            let taken = scope.vals.contains_key(&name.text)
                || scope.groups.contains(&name.text)
                || self.names.contains(&format!("{}{}", scope.prefix(), name.text));
            if taken && !self.diagnostics.iter().any(|d| d.code == Code::E002 && d.span == name.span) {
                self.err(
                    Code::E002,
                    name.span,
                    format!("`{}` is already a name here, and a block's binder may not shadow it", name.text),
                );
            }
        }
        if n == 0 {
            return;
        }
        if n > MAX_FLAT {
            self.err(Code::E103, b.span, format!("{n} copies is more than {MAX_FLAT}"));
            return;
        }
        let block_prefix = keys::block(scope.prefix(), st.id.0);
        // a ring: copies the representative's turns.  One inside another is refused (E022) and
        // expanded as the cycle it is besides, so what it makes is still there to be named; and
        // its index, read anywhere in its body, varies nothing (E015)
        let ring = match (b.kind, &b.about) {
            (BlockKind::Ring, Some(_)) if scope.block.ring.is_some() => {
                self.once(Code::E022, st.span, "a `ring` inside a `ring` is not supported: turn the \
                    inner one's copies about a centre the outer ring does not move, outside it");
                None
            }
            (BlockKind::Ring, Some(about)) => {
                let i = b.binder.as_ref().map_or("", |n| n.text.as_str());
                for &s in &b.index_reads {
                    self.once(Code::E015, s, format!("`{i}` is a `ring`'s index: every copy is the \
                        first turned, so there is nothing for it to vary — reach a neighbour by \
                        `next` or `prev`"));
                }
                let written = (block_prefix.clone(), about.clone(), scope.clone(), n, st.span);
                self.rings.written.push(written);
                Some(block_prefix.clone())
            }
            _ => None,
        };
        let mut ranges: Vec<(usize, usize)> = Vec::new();
        for k in 0..n {
            let mut copy = self.copy_opened(b, st, scope, path, (k, n), edges, items,
                                            &block_prefix, ring.as_deref());
            let (sc, sub, p2) = &mut *copy;
            let from = self.out.len();
            self.body(&b.body, sc, sub, p2, depth + 1);
            // the trailing joint's relations, stated between this copy and the
            // next: every copy for a cycle (the wrap seals the loop),
            // all but the last for a repeat, whose final corner is simply not
            // stated (issue #38).  The joint is the *block's* statement, so it
            // gets the `cyc` a repeat's own body does not — a wrapping kind's
            // scope already carries it.
            if let Some(j) = &b.joint {
                if b.kind.wraps() {
                    self.body(&j.stmts, sc, sub, p2, depth + 1);
                } else if k + 1 < n {
                    sc.block.cyc = Some(Cyc { prefix: block_prefix.clone(), k, n });
                    self.body(&j.stmts, sc, sub, p2, depth + 1);
                }
                ranges.push((from, self.out.len()));
            }
        }
        if let Some(j) = &b.joint {
            self.weld(j, b.kind, &block_prefix, n, &ranges);
        }
    }

    /// What a block's copy `k` of `n` is walked in: its scope, its numbers and its path, what it
    /// calls its edge or its item named.
    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    fn copy_opened(
        &mut self,
        b: &Block,
        st: &Stmt,
        scope: &Scope,
        path: &[PathStep],
        (k, n): (usize, usize),
        edges: &[(&Name, &[super::Link])],
        items: Option<(&Name, &[super::lists::Item])>,
        block_prefix: &str,
        ring: Option<&str>,
    ) -> Box<(Scope, Vals, Vec<PathStep>)> {
        // each copy a frame of its own — its binder, then what its body defines — over the
        // numbers around the block, shared by every copy and never copied (#405)
        let mut sub = Vals::over(scope.vals.clone());
        edges.iter().map(|(v, _)| *v).chain(items.map(|(v, _)| v))
            .for_each(|v| sub.bind(&v.text));
        if let Some(i) = &b.binder {
            sub.insert(i.text.clone(), Aff::num(k as f64));
        }
        // an item that is a group of numbers is a group by the copy's name for it, handed on
        // as one (`Hole(h)`)
        let mut groups = scope.groups.clone();
        if let Some((var, items)) = items {
            for (member, a) in &items[k] {
                sub.insert(format!("{}{member}", var.text), a.clone());
            }
            if items[k].iter().any(|(member, _)| !member.is_empty()) {
                groups = std::rc::Rc::new(
                    scope.groups.iter().cloned().chain([var.text.clone()]).collect());
                let key = format!("{block_prefix}{k}.{}", var.text);
                self.names.insert(key.clone());
                self.group_names.insert(key);
            }
        }
        for (var, links) in edges {
            let key = format!("{block_prefix}{k}.{}", var.text);
            match &links[k] {
                Link::Edge(r, sc) => self.aliases.push((key, r.clone(), sc.clone())),
                // a face of corners: its run from corner `k` to the next, drawn once under the
                // face whatever walks it — the face's own geometry, read where the face is,
                // hidden as the face's own closing lines are
                Link::Run { from, to, scope: sc, key: run } => {
                    if self.names.insert(run.clone()) {
                        self.edge_names.insert(run.clone(), crate::model::EntKind::Line);
                        let at = Span::at(var.span.lo as usize);
                        let name = Name { text: run.clone(), span: at };
                        let hidden = crate::style::Classes::one("closure");
                        let line = Decl::line(crate::syntax::DeclName::Key(name), from.clone(),
                                              to.clone(), hidden);
                        self.emit(StmtKind::Decl(line), st, sc, path);
                    }
                    let root = Scope::absolute();
                    self.aliases.push((key, Ref::dotted(run, var.span), root));
                }
            }
        }
        let sc = Scope {
            owner: scope.owner.clone(),
            access: scope.access.clone(),
            found: scope.found,
            whole: scope.whole,
            typed: scope.typed.clone(),
            prefixes: std::iter::once(format!("{block_prefix}{k}."))
                .chain(scope.prefixes.iter().cloned())
                .collect(),
            // `next` and `prev` mean something only where the copies close
            closed: scope.closed,
            forbidden: scope.forbidden.clone(),
            groups,
            vals: std::rc::Rc::new(sub.clone()),
            sides: scope.sides.clone(),
            module: scope.module,
            block: InBlock {
                cyc: b.kind.wraps().then(|| Cyc { prefix: block_prefix.to_string(), k, n }),
                ring: match ring {
                    Some(prefix) => Some(super::Ring { prefix: prefix.to_string(), turned: k > 0 }),
                    None => scope.block.ring.clone(),
                },
                // the prefix just built is the block's id, so every declaration
                // below is a copy, however deep and through however many instances
                copies: true,
            },
            stamps: scope.stamps.clone(),
            pred: PredWalk {
                pass: scope.pred.pass.clone(),
                written: None,
                held: scope.pred.held,
            },
            reading: None,
            stands: scope.stands.clone(),
        };
        let mut p2 = path.to_vec();
        p2.push(PathStep::Copy { block: st.id, index: k as u32 });
        Box::new((sc, sub, p2))
    }

    /// How many statements the walk has made, counting those held aside while a deferred block
    /// is expanded into a vector of its own (`expand_pending`).
    pub(super) fn emitted(&self) -> usize {
        self.out.len() + self.aside.held
    }

    /// An expanded statement keeps the id of the statement it came from.
    ///
    /// It is **the same statement** — a `cycle` of thirty makes thirty things from one line of
    /// source, and the line is what a caret lands on, what a splice edits and what a span points
    /// at.  What tells the thirty apart is the `path`, which is already on every `Site`.
    ///
    /// Minting a fresh id per copy would make each look like a statement of its own, and every
    /// consumer that turns an id back into source — `Elaborated::retext`, `adopt`, `edit::remove`
    /// — would find nothing there.  The multiplicity that a fresh id used to hide is exactly what
    /// `commit_seeds` needs to see: an id reached more than once has no single pose to record.
    pub(super) fn emit(&mut self, kind: StmtKind, st: &Stmt, scope: &Scope, path: &[PathStep]) {
        if let StmtKind::Decl(d) = &kind {
            if d.kind == crate::model::EntKind::Solid {
                self.faces.solids.insert(d.name.key().text.clone());
            }
        }
        let stmt = Stmt { id: st.id, kind, span: st.span, chained: st.chained };
        self.out.push((stmt, path.to_vec(), scope.clone()));
    }
}

impl Walk<'_> {
    /// A point drawn in further planes (`point in P, G`, §6.7) is drawn in each by a **twin**: a
    /// point of its own there, keyed `{point}@{k}` and called by the point's name, seeded where
    /// the point is (`hint(at: point)`, read in space and seen in the twin's plane).  The
    /// elaborator ties each to the point in space (`Expansion::twins`).  `local` is the point's
    /// name as its scope reads it.
    fn twins_of(&mut self, d: &Decl, local: &str) -> Vec<Decl> {
        let point = d.name.key().text.clone();
        let at = Span::at(d.name.span().lo as usize);
        d.membership.also().iter().enumerate().map(|(k, plane)| {
            self.twin(&point, format!("{point}@{}", k + 1), at, Ref::new(local), plane.clone())
        }).collect()
    }

    /// The twin of `point` keyed `key`, drawn in `plane` and seeded at `seed` (the point as the
    /// scope it is declared in reads it), its name an empty span at `at` — recorded, so the
    /// elaborator ties it (`Expansion::twins`).
    fn twin(&mut self, point: &str, key: String, at: Span, seed: Ref, plane: Ref) -> Decl {
        self.names.insert(key.clone());
        self.twins.push((point.to_string(), key.clone()));
        let name = crate::syntax::DeclName::Key(Name { text: key, span: at });
        let mut twin = Decl::point(name, [0.0; 2], Some(crate::syntax::AtRef::at(seed)));
        twin.membership = crate::syntax::Membership::written_at(plane, at);
        twin
    }

    /// **A point drawn in a plane said to be on another is drawn in that one too** (§6.7,
    /// §6.21, #211): `gear.M coincident q`, where `gear.M` is drawn in `p` and `q` is a plane,
    /// is `gear.M` drawn in `q` by a twin, as `in p, q` would draw it — the statement made the
    /// twin's declaration in place of a row, so what is drawn in `q` reads the point there.  It
    /// is said here, once every declaration is walked, because the memberships the elaborator
    /// reads first must know the twin; a point that is drawn in no plane yet is left to
    /// `planes::incidences`, which draws it in the plane, and one already drawn in it to its row.
    /// The point is said first: `q coincident gear.M` puts the plane through the point, a row (a
    /// plane dropped through a point, `edit::add_datum`, may lie on its plane).  A claim, a
    /// derivative, a set's application and a ring's statement say a row as written.
    pub(super) fn drawn_incidences(&mut self, alias: &BTreeMap<String, String>) {
        if self.sym.is_some() {
            return; // a traced body is solved for its point, never drawn
        }
        let units = self.units;
        // a plane or a point is never a face's name past a solid
        let solids = BTreeSet::new();
        let standard = self.standard.clone();
        let at = |r: &Ref, sc: &Scope, names: &BTreeSet<String>| {
            Lookup { names, solids: &solids, alias, units, standard: &standard }.find(r, sc)
                .and_then(|(abs, rest)| rest.is_empty().then_some(abs))
        };
        // every declaration walked, by its absolute name, and the standard datums, walked after
        // the document's own (`finish`) but planes and a point it may name like any other
        let mut decls: Vec<(String, &Decl, Scope)> =
            self.out.iter().filter_map(|(st, _, sc)| match &st.kind {
                StmtKind::Decl(d) => Some((d.name.key().text.clone(), d, sc.clone())),
                _ => None,
            }).collect();
        if let Some((comp, scope)) = self.datums() {
            decls.extend(comp.body.iter().filter_map(|st| match &st.kind {
                StmtKind::Decl(d) => Some((format!("std.{}", d.name.key().text), d, scope.clone())),
                _ => None,
            }));
        }
        let planes: BTreeSet<String> = decls.iter()
            .filter(|(_, d, _)| d.kind == EntKind::Frame)
            .map(|(key, ..)| key.clone())
            .collect();
        // and a frame's own (#542), made after the document under the frame's name
        let own: BTreeSet<String> = self.standard.own.iter()
            .filter_map(|(d, &kind)| (kind == EntKind::Frame).then(|| d.clone()))
            .collect();
        let is_plane = |key: &str| planes.contains(key)
            || super::frame_datum(key).is_some_and(|(_, d)| own.contains(d));
        // each point its declaration draws in a plane, with every plane it is drawn in, first
        // first.  One its instance's `in` puts in a view stands in space to the component that
        // declares it, which says where it stands whatever view the instance is put in: its
        // statements read as a point in space's (`planes::incidences`)
        let mut drawn: BTreeMap<String, Vec<String>> = BTreeMap::new();
        for (key, d, sc) in &decls {
            use crate::syntax::Source;
            if d.kind != EntKind::Point || d.membership.source() == Source::Instance {
                continue;
            }
            let Some(first) = d.membership.plane().and_then(|r| at(r, sc, &self.names)) else {
                continue;
            };
            let also = d.membership.also().iter().filter_map(|r| at(r, sc, &self.names));
            drawn.insert(key.clone(), std::iter::once(first).chain(also).collect());
        }
        for i in 0..self.out.len() {
            let (st, _, sc) = &self.out[i];
            let StmtKind::Relation(r) = &st.kind else { continue };
            if r.claim || r.initially || r.reads_rate() || r.along.is_some() || r.space
                || sc.block.ring.is_some() {
                continue;
            }
            let Some(w) = r.form.written() else { continue };
            let [rp, rq] = &w.ops[..] else { continue };
            if !w.contact() || !w.args.is_empty() {
                continue;
            }
            // the point first: `P coincident p` puts the plane through the point, by a row
            let (Some(point), Some(plane)) = (at(rp, sc, &self.names), at(rq, sc, &self.names))
            else {
                continue;
            };
            let (rp, rq) = (rp.clone(), rq.clone());
            let Some(images) = drawn.get_mut(&point) else { continue };
            if !is_plane(&plane) || images.contains(&plane) {
                continue;
            }
            // past the twins `in` made, and any a name already holds
            let mut k = images.len();
            while self.names.contains(&format!("{point}@{k}")) {
                k += 1;
            }
            images.push(plane);
            let span = Span::at(rp.span.lo as usize);
            let twin = self.twin(&point, format!("{point}@{k}"), span, rp, rq);
            self.out[i].0.kind = StmtKind::Decl(twin);
        }
    }
}

impl Walk<'_> {
    /// **A region as a solid** (§6.21): `blank := solid(R)`, its one operand a set, is the points
    /// inside it — the solid made `Sweep::Region` over a hidden point keyed `{solid}#probe`
    /// (held, in space), and `probe in R` stated beside it, in the notation a document puts a point
    /// in a set by (#1954) — so `solid(R)` and `solid({ q | q in R })` are one thing, the set's
    /// body is applied to the probe as any use applies it, and the bounds it puts there are the
    /// solid's terms (`constrain`).
    /// `None` for any other declaration.
    /// `set` is the solid's set (`region_set`).
    fn region_of(&mut self, d: &mut Decl, local: &str, set: Option<Ref>)
        -> Option<(Decl, crate::syntax::Relation)> {
        use crate::syntax::Sweep;
        let set = set?;
        let at = Span::at(d.name.span().lo as usize);
        let key = keys::probe(&d.name.key().text);
        self.names.insert(key.clone());
        self.sets.probes.push(key.clone());
        self.sets.of_solids.insert(key.clone());
        let probe = keys::probe(local);
        d.children.clear();
        d.sweep = Some(Sweep::Region { probe: Ref::new(&probe) });
        let mut within = applied(&probe, set, "inside", at);
        if let Some(w) = within.form.written_mut() {
            w.lowered = crate::syntax::Lowered::Set;
        }
        Some((super::sets::probe(key, at), within))
    }

    /// **A set's envelope** (#283): `flank := envelope(S, under: m, …)`, its first operand a set,
    /// is the envelope of `S`'s surface — the operand made a hidden point keyed `{flank}#probe`
    /// (held, in space) and `probe coincident S` stated beside it, so the set's body is applied to
    /// the probe as any use applies it, and what it states there is the surface the envelope reads
    /// (a cone's angle, a cylinder's distance: `program::envelopes`), never a row.  A meshing's
    /// flank that is a set is read the same way, its two keyed `{contact}#first#probe` and
    /// `{contact}#second#probe`.  Empty for any other declaration.
    fn envelope_of(&mut self, d: &mut Decl, local: &str, sc: &Scope)
        -> Vec<(Decl, crate::syntax::Relation)> {
        let slots: &[(usize, &str)] = match d.kind {
            crate::model::EntKind::Envelope => &[(0, "")],
            crate::model::EntKind::Meshing => &[(0, "#first"), (1, "#second")],
            _ => return Vec::new(),
        };
        let mut made = Vec::new();
        for &(i, which) in slots {
            let Some(set) = self.set_operand(d, i, sc) else { continue };
            let at = Span::at(d.name.span().lo as usize);
            let key = keys::probe(&format!("{}{which}", d.name.key().text));
            self.names.insert(key.clone());
            let probe = keys::probe(&format!("{local}{which}"));
            d.children[i] = vec![Kid::Ref(Ref::new(&probe))];
            made.push((super::sets::probe(key, at), applied(&probe, set, "coincident", at)));
        }
        made
    }

    /// The set a region solid (`taken := solid(run)`) is of, where it is one (`set_named`).
    fn region_set(&mut self, d: &Decl, sc: &Scope) -> Option<(Ref, String, bool)> {
        use crate::syntax::Sweep;
        if d.kind != crate::model::EntKind::Solid || !matches!(d.sweep, Some(Sweep::Body)) {
            return None;
        }
        self.set_named(d, 0, sc)
    }

    /// **A solid of a set that says a face family** (#744), read as that family (`said::family`):
    /// its station keyed by its count (`#f0`) and not by where it is written, since what it builds
    /// reads its running number's name (`solid::reads`), and a write-back above it moves the
    /// offset and not the drawing.  `None` where the solid's set says none.
    fn family_said(&mut self, d: &Decl, sc: &Scope) -> Option<Decl> {
        let (_, abs, _) = self.region_set(d, sc)?;
        let site = self.sets.made.get(&abs).filter(|s| s.scope().prefix() == sc.prefix())?;
        let (mut spec, interval) = super::said::family(site.lit())?;
        if interval {
            let m = format!("a face family runs over a declared parameter (#398): `param {0}: \
                Scalar over (a, b)` and `solid({{ p | some {0}: p in Station(…).f at {0} }})`, \
                with no interval of its own", spec.swept.text);
            self.once(Code::E103, spec.swept.span, m);
        }
        spec.instance.name.text = format!("#f{}", self.held.families);
        self.held.families += 1;
        let mut made = d.clone();
        made.children.iter_mut().for_each(Vec::clear);
        made.sweep = Some(crate::syntax::Sweep::Family(Box::new(spec)));
        Some(made)
    }

    /// **The sweep a set written by hand says** (#744), where the solid naming it stands in the
    /// scope the set was written in: its names read as what they name there — a face, a line, an
    /// axis, a solid, by what declared them, or of a kind not known yet — and its numbers as
    /// written, so it is read as a family's instance is (`said`).  A family's instance is read
    /// where it is bound, in its own scope, never here.  `deep` is how many sets, each written over
    /// the next, this one is read through.
    fn said_by_hand(&self, abs: &str, sc: &Scope, deep: usize) -> Option<super::said::Gathered> {
        let site = self.sets.made.get(abs)?;
        if site.scope().prefix() != sc.prefix() {
            return None;
        }
        let alias = super::resolve::Lazy::new(self);
        // each name looked up once: a face is named by several of a set's statements
        let known = std::cell::RefCell::new(BTreeMap::<String, Option<EntKind>>::new());
        let declared = |name: &Ref| -> Option<EntKind> {
            let (key, rest) = self.look(&alias).find(name, sc)?;
            if !rest.is_empty() {
                return None;
            }
            let mut kinds = self.out.iter().filter_map(|(st, _, _)| match &st.kind {
                StmtKind::Decl(d) if d.name.key().text == key => Some(d.kind),
                StmtKind::Chain(c) if c.closed && c.name.key().text == key => Some(EntKind::Face),
                _ => None,
            });
            // (`n := base at τ` is held as each thing it may be till its base is told)
            let kind = kinds.next()?;
            kinds.all(|k| k == kind).then_some(kind)
        };
        let kind = |r: &Ref| -> Option<super::said::Bound> {
            let name = crate::syntax::ref_text(r);
            let cached = known.borrow().get(&name).copied();
            Some(super::said::Bound::Own(cached.unwrap_or_else(|| {
                let k = declared(r);
                known.borrow_mut().insert(name, k);
                k
            })))
        };
        let made = |r: &Ref| self.said_of(r, sc, &alias, deep);
        let by = super::said::Reader { prog: self.prog, module: sc.module, made: &made };
        by.gather(site.lit(), &kind, &super::said::as_written, deep)
    }

    /// **What the set `abs` says, and the scope whose words it says it in** (#744): a family's
    /// instance's as its call was read, one written by hand where it is written — a component's
    /// too (`solid(k.w)`) — and one that says only `p in k.w`, of a set made elsewhere, that set's.
    fn said_where_made(&self, abs: &str, deep: usize) -> Option<(super::said::Gathered, Scope)> {
        if let Some(read) = self.said.get(abs) {
            return Some(read.clone());
        }
        let site = self.sets.made.get(abs)?;
        let sc = site.scope();
        if let Some(g) = self.said_by_hand(abs, sc, deep) {
            return Some((g, sc.clone()));
        }
        let other = super::said::only_in(site.lit()).filter(|_| deep < super::said::DEEP)?;
        let alias = super::resolve::Lazy::new(self);
        let (abs, rest) = self.look(&alias).raw(other, sc)?;
        rest.is_empty().then(|| self.said_where_made(&abs, deep + 1)).flatten()
    }

    /// What the set `r` names in `sc` says, in the words of `sc`, for one written over it: a
    /// family's instance's as its call was read, or one written by hand there.  `None` for one
    /// made in another scope, whose words these are not.
    fn said_of(&self, r: &Ref, sc: &Scope, alias: &super::resolve::Lazy, deep: usize)
        -> Option<super::said::Gathered> {
        let (abs, rest) = self.look(alias).raw(r, sc)?;
        if !rest.is_empty() || deep >= super::said::DEEP {
            return None;
        }
        match self.said.get(&abs) {
            Some((g, at)) => (at.prefix() == sc.prefix()).then(|| g.clone()),
            None => self.said_by_hand(&abs, sc, deep + 1),
        }
    }

    /// **An ordinate along a world axis is one along its section's normal** (#744), where the
    /// section is drawn straight in one of the world's planes square to that axis: `std.origin
    /// distance(>= a, along: std.y) p` beside a section on `std.front`, whose normal runs against
    /// y, is an ordinate of at most `-a` along it.  Read of the datums' own declarations.  `None`
    /// where the section's plane, or what the ordinate is read from, is anything the drawing
    /// places: which way it faces and where it stands is the solve's, and the set stays the region
    /// its body says (`solid::defined` reads one held there).
    fn squared(&self, g: &mut super::said::Gathered, at: &Scope) -> Option<()> {
        use super::said::negated;
        use crate::syntax::Arg;
        let alias = super::resolve::Lazy::new(self);
        let datum = |r: &Ref, sc: &Scope| -> Option<String> {
            let (abs, rest) = self.look(&alias).raw(r, sc)?;
            rest.is_empty().then(|| abs.strip_prefix("std.").map(str::to_string)).flatten()
        };
        let section = g.says.inside.clone()?;
        let face = self.look(&alias).raw(&section, at).filter(|(_, rest)| rest.is_empty())?.0;
        let normal = self.datum_dir(&self.world_plane(&face, &alias, 0)?)?;
        for o in std::mem::take(&mut g.across) {
            if datum(&o.from, at)? != "origin" {
                return None;
            }
            let along = self.datum_dir(&datum(&o.axis, at)?)?;
            let (lo, hi) = match along.iter().zip(&normal).map(|(a, b)| a * b).sum::<f64>() {
                c if c == 1.0 => (o.lo, o.hi),
                c if c == -1.0 => (o.hi.map(negated), o.lo.map(negated)),
                _ => return None,
            };
            // nothing the other way round is nothing, not a nothing below it (`-0.0`)
            let end = |a: Arg| match a {
                Arg::Dim { text, span } if value_of(&text, &*at.vals, self.units) == Ok(0.0) => {
                    Arg::Dim { text: "0".into(), span }
                }
                other => other,
            };
            g.says.between(section.clone(), lo.map(end), hi.map(end))?;
        }
        Some(())
    }

    /// The world's plane what `abs` declares is drawn straight in, by its name in `std` — a face
    /// or a chain by every edge of it, an edge by its own points where it says none itself — or
    /// `None`: one in a frame, on two planes, or in one the drawing places.
    fn world_plane(&self, abs: &str, alias: &super::resolve::Lazy, deep: usize) -> Option<String> {
        let mut made = self.out.iter().filter(|(st, _, _)| match &st.kind {
            StmtKind::Decl(d) => d.name.key().text == abs,
            StmtKind::Chain(c) => c.name.key().text == abs,
            _ => false,
        });
        let (st, _, sc) = made.next()?;
        if made.next().is_some() || deep > 4 {
            return None;
        }
        let of: Vec<&Ref> = match &st.kind {
            StmtKind::Chain(c) => c.links.iter().collect(),
            StmtKind::Decl(d) => {
                let mut path = d.membership.path();
                if let Some(plane) = path.next() {
                    let (abs, rest) = self.look(alias).raw(plane, sc)?;
                    let alone = path.next().is_none() && d.membership.also().is_empty()
                        && rest.is_empty();
                    return abs.strip_prefix("std.").filter(|_| alone).map(str::to_string);
                }
                d.children.iter().flatten().map(Kid::as_ref).collect::<Option<_>>()?
            }
            _ => return None,
        };
        let mut planes = of.into_iter().map(|r| {
            let (abs, rest) = self.look(alias).raw(r, sc)?;
            rest.is_empty().then(|| self.world_plane(&abs, alias, deep + 1)).flatten()
        });
        let first = planes.next()??;
        planes.all(|p| p.as_deref() == Some(first.as_str())).then_some(first)
    }

    /// The way a world datum runs, a plane's its normal, as `std` declares it: an axis by the
    /// direction it is fixed to, a plane by the two axes it is drawn on.  `None` for no such datum.
    fn datum_dir(&self, name: &str) -> Option<[f64; 3]> {
        use crate::syntax::{Arg, OpArg};
        let (comp, _) = self.datums()?;
        let d = comp.body.iter().find_map(|st| match &st.kind {
            StmtKind::Decl(d) if d.name.key().text == name => Some(d),
            _ => None,
        })?;
        match d.kind {
            crate::model::EntKind::Axis => comp.body.iter().find_map(|st| {
                let StmtKind::Relation(r) = &st.kind else { return None };
                let w = r.form.written().filter(|w| w.word.text == "fix" && w.ops[0].root.text == name)?;
                w.args.iter().find_map(|a| match a {
                    OpArg::Vector { key: Some(k), parts, .. } if k.text == "dir" => {
                        let v: Vec<f64> = parts.iter().map(|p| match p {
                            Arg::Dim { text, .. } => {
                                crate::expr::literal(&crate::expr::unhomed(text))
                            }
                            Arg::Seed { value, .. } => Some(*value),
                            _ => None,
                        }).collect::<Option<_>>()?;
                        v.try_into().ok()
                    }
                    _ => None,
                })
            }),
            crate::model::EntKind::Frame => {
                let mut on = d.children.iter().flatten().filter_map(Kid::as_ref);
                let (u, v) = (on.next()?, on.next()?);
                Some(crate::space::cross(self.datum_dir(&u.root.text)?, self.datum_dir(&v.root.text)?))
            }
            _ => None,
        }
    }

    /// **The line a frame turns about** (#744), as the statements holding its joint say
    /// (`l coincident(sense: same) f.axis`, `fix(ratio == r, advance == 0mm) f`: `std.motion`'s
    /// `turns`), with the scope that names it, and `turn`'s ends brought to the angle about it,
    /// `r` radians a radian of the roll.  Every statement naming the frame where the set stands is
    /// walked before the solid (`above`).  `None` for a joint said any other way, or not yet known
    /// to be a turn: the set stays the region its body says, which reads the solved motion.
    fn turning(&self, turn: &mut super::said::Turn, at: &Scope) -> Option<(Ref, Scope)> {
        use crate::syntax::{Arg, OpArg};
        let alias = super::resolve::Lazy::new(self);
        let look = self.look(&alias);
        let (frame, rest) = look.raw(&turn.axis, at)?;
        if !rest.is_empty() {
            return None;
        }
        let axis = format!("{frame}.axis");
        // the frame or its axis, as a relation's operand names it
        let named = |r: &Ref, sc: &Scope| -> Option<String> {
            let (abs, rest) = look.raw(r, sc)?;
            Some(match rest.is_empty() { true => abs, false => format!("{abs}.{}", rest.join(".")) })
        };
        let (mut line, mut ratio, mut advance) = (None, None, None);
        for (st, _, sc) in self.out.iter() {
            let StmtKind::Relation(r) = &st.kind else { continue };
            let Some(w) = r.form.written() else { continue };
            let ops: Vec<Option<String>> = w.ops.iter().map(|o| named(o, sc)).collect();
            let reads = |o: &Option<String>| {
                o.as_deref().is_some_and(|o| o == frame || o.starts_with(&format!("{frame}.")))
            };
            if r.claim || !ops.iter().any(reads) {
                continue;
            }
            match (w.word.text.as_str(), ops.as_slice()) {
                ("coincident", [a, b]) => {
                    let k = usize::from(a.as_deref() == Some(axis.as_str()));
                    let same = w.sel("sense").as_deref() == Some("same") && w.args.len() == 1;
                    if [a, b][1 - k].as_deref() != Some(axis.as_str()) || !same {
                        return None;
                    }
                    let l = [a, b][k].as_ref()?;
                    let drawn = self.out.iter().any(|(st, _, _)| matches!(&st.kind,
                        StmtKind::Decl(d) if d.kind == crate::model::EntKind::Line
                            && d.name.key().text == *l));
                    if !drawn || line.replace((w.ops[k].clone(), sc.clone())).is_some() {
                        return None;
                    }
                }
                ("fix", [f]) if f.as_deref() == Some(frame.as_str()) => {
                    for a in &w.args {
                        // (a number of the drawing, not one the solve finds)
                        let OpArg::Slot { key, arg: Arg::Seed { value, pinned: true, .. } } = a
                        else {
                            return None;
                        };
                        let slot = match key.text.as_str() {
                            "ratio" => &mut ratio,
                            "advance" => &mut advance,
                            _ => return None,
                        };
                        if slot.replace(*value).is_some() {
                            return None;
                        }
                    }
                }
                _ => return None,
            }
        }
        let ratio = ratio.filter(|r| *r != 0.0)?;
        if advance != Some(0.0) {
            return None;
        }
        if ratio != 1.0 {
            for end in [&mut turn.ends.0, &mut turn.ends.1] {
                let Arg::Dim { text, .. } = end else { return None };
                *text = format!("({}) * ({text})", crate::syntax::num(ratio));
            }
            // one that turns the other way runs the interval from its far end
            if ratio < 0.0 {
                std::mem::swap(&mut turn.ends.0, &mut turn.ends.1);
            }
        }
        turn.frame = false;
        line
    }

    /// **A number a set family writes itself** (`-t`, `tan(angle / 2)`, a constant of its file)
    /// read where the family is, its formals bound and its file's constants in reach: the number
    /// it comes to, which reads alike in every scope.  `None` where it is over an unknown or over
    /// the geometry, or is not defined there: the set stays a region, its body applied in its own
    /// scope, which reads it or says why not.
    fn said_number(&self, text: &str, span: Span, sc: &Scope) -> Option<crate::syntax::Arg> {
        let t = self.settle_text(text, &sc.vals, sc).ok()?;
        let read = crate::expr::parse_in(&t, self.units).ok()?.body.deps();
        read.is_empty().then_some(crate::syntax::Arg::Dim { text: t, span })
    }

    /// What `said` names, by names the solid's own scope reads: the call that made the set stands
    /// in another, `at`, so each is an alias (`keys::said_name`) read there — never whatever the
    /// solid's scope calls by the same name.  `solid` is the solid's absolute name, `local` its
    /// name in its scope.
    fn said_elsewhere(&mut self, said: &mut super::said::Said, solid: &str, local: &str,
                      at: &Scope) {
        let refs = std::iter::once(&mut said.of).chain(said.sweep.references_mut())
            .chain(said.seen_from.as_mut());
        for (k, r) in refs.enumerate() {
            let own = Ref { root: Name { text: super::keys::said_name(local, k), span: r.span },
                            path: Vec::new(), span: r.span };
            self.aliases.push((super::keys::said_name(solid, k), std::mem::replace(r, own), at.clone()));
        }
    }

    /// The set a declaration's `i`th operand names, where it names one.
    fn set_operand(&mut self, d: &Decl, i: usize, sc: &Scope) -> Option<Ref> {
        // a region's boundary, `boundary(S)` (#783): its surface, which the probe is put on
        if let [Kid::Ref(set)] = d.children.get(i).map(Vec::as_slice).unwrap_or(&[]) {
            if let Some(of) = set.surface_of() {
                let mut bare = d.clone();
                bare.children[i] = vec![Kid::Ref(of)];
                return self.set_named(&bare, i, sc).map(|_| set.clone());
            }
        }
        self.set_named(d, i, sc).map(|(set, _, _)| set)
    }

    /// `set_operand`, with the set's absolute name and whether the name was found as an instance
    /// that is one made before (`same`, #415), the absolute name then that one's.
    pub(super) fn set_named(&mut self, d: &Decl, i: usize, sc: &Scope)
        -> Option<(Ref, String, bool)> {
        let [Kid::Ref(set)] = d.children.get(i).map(Vec::as_slice).unwrap_or(&[]) else {
            return None;
        };
        // a plain name declared in scope, as a family's instance is (`taken := solid(run)`), is
        // read off the names without the alias table, which a region asked for per solid would
        // build afresh each time (`Lookup::raw`'s order: each prefix, then the bare name) — and
        // so is one that is an instance made before
        let plain = set.path.is_empty() && !matches!(set.root.text.as_str(), "next" | "prev");
        let candidates = sc.prefixes.iter().map(|p| format!("{p}{}", set.root.text))
            .chain((!sc.closed).then(|| set.root.text.clone()));
        // (an alias by the walk's index of them, not a look through every one, #994)
        self.index_aliases();
        let first = candidates.filter(|_| plain).find(|abs| {
            self.names.contains(abs) || self.same.sets.contains_key(abs)
                || self.alias_keys.borrow().1.contains_key(abs)
        });
        let (found, through) = match first {
            Some(abs) if self.names.contains(&abs) => (Some((abs, Vec::new())), false),
            Some(abs) if self.same.sets.contains_key(&abs) => {
                (Some((self.same.sets[&abs].clone(), Vec::new())), true)
            }
            _ => {
                let alias = self.alias_table();
                (self.look(&alias).raw(set, sc), false)
            }
        };
        let Some((abs, rest)) = found else { return None };
        if !rest.is_empty() || !self.sets.made.contains_key(&abs) {
            return None;
        }
        Some((set.clone(), abs, through))
    }
}

impl Walk<'_> {
    /// The solid a face is listed by, its name from that solid and its path, by what the face
    /// stands for (`disc.opening.rim`): the faces the elaborator gave the walk, looked up by name
    /// (`FaceState::index`), so a set costs the same over a body of any size.
    pub(super) fn face<'s>(&'s self, abs: &'s str)
        -> Option<(&'s str, &'s str, &'s crate::solid::faces::FacePath, &'s super::Listed)> {
        // a solid's name is a prefix of its faces': each prefix ending at a dot, the shortest
        // first, as the solids are ordered
        let mut ends = abs.char_indices().filter(|&(_, c)| c == '.').map(|(k, _)| k);
        ends.find_map(|end| {
            let (solid, rest) = (&abs[..end], &abs[end + 1..]);
            let (key, listed) = self.faces.given.get_key_value(solid)?;
            let &k = self.faces.index.get(solid)?.get(rest)?;
            Some((key.as_str(), rest, &listed.paths[k], listed))
        })
    }

    /// Which of solid `solid`'s names are names of one face, read in `layer` (#1930): none where its
    /// boundary is not read.  That it was asked is kept, to be read again where the drawing solves.
    pub(super) fn flush(&self, solid: &str, listed: &super::Listed, layer: usize) -> Option<&crate::solid::faces::Flush> {
        let layered = self.faces.given.get(solid)?.read.as_ref().ok()?;
        debug_assert!(listed.read.is_ok());
        if !self.faces.claiming {
            self.faces.flush.borrow_mut().entry((solid.to_string(), layer)).or_insert(self.faces.at);
        }
        Some(layered.flush(layer))
    }

    /// Whether two names, each by what it stands for, name one face of a solid (#1930), read in the
    /// layer the prefix `at` stands in: two operands' faces flush with one another.
    pub(super) fn one_face(&self, a: &str, b: &str, at: &str) -> bool {
        let (Some((solid, ra, pa, listed)), Some((other, rb, pb, _))) = (self.face(a), self.face(b)) else {
            return false;
        };
        let layer = listed.layers.layer(at, &[pa, pb]);
        solid == other && self.flush(solid, listed, layer).is_some_and(|f| f.one(ra, rb))
    }

    /// Whether the whole of the face `me` stands for is among the faces `of` of `solid` (#1930), none
    /// of which goes by its name.
    pub(super) fn lies_among<'s>(&self, me: &str, solid: &str, of: impl IntoIterator<Item = &'s str>, at: &str) -> bool {
        let Some((home, face, path, listed)) = self.face(me).filter(|f| f.0 == solid) else { return false };
        let layer = listed.layers.layer(at, &[path]);
        self.flush(home, listed, layer).is_some_and(|f| f.among(face, of))
    }

    /// The one name of the face `abs` stands for, where it stands for a face of several, read in the
    /// layer the prefix `at` stands in: what an instance given it is told by (`same`).
    pub(super) fn face_once(&self, abs: String, at: &str) -> String {
        let Some((solid, face, path, listed)) = self.face(&abs) else { return abs };
        let layer = listed.layers.layer(at, &[path]);
        match self.flush(solid, listed, layer).map(|f| f.first(face)).filter(|f| *f != face) {
            Some(first) => format!("{solid}.{first}"),
            None => abs,
        }
    }

    /// **The faces a set left out unasked, being apart from the one it asks `meets` of, kept**
    /// (#994): `face` and `apart` as `apart_from` gives them, of the set `q` over
    /// `listed` — one `Pruned`, its list of faces the one every set listing them alike shares, and
    /// none where the same is kept already, which is the set's application's too (#1901).
    pub(super) fn prune(&mut self, q: &super::queries::Query, solid: &str, face: String, listed: &[String],
        apart: Vec<(u32, u32)>) {
        let next = self.faces.lists.len();
        let (faces, &order) = match self.faces.lists.get_key_value(listed) {
            Some(found) => found,
            None => {
                self.faces.lists.insert(listed.into(), next);
                self.faces.lists.get_key_value(listed).expect("inserted")
            }
        };
        let faces = faces.clone();
        let key = (q.at, solid.to_string(), face, order, apart);
        let place = match self.faces.recorded.get(&key) {
            Some(&k) => k,
            None => {
                let k = self.faces.pruned.len();
                let (at, solid, face, _, apart) = key.clone();
                self.faces.recorded.insert(key, k);
                self.faces.pruned.push(super::Pruned { solid, face, faces, apart, at });
                k
            }
        };
        let s = self.selecting(&q.by);
        s.asked = true;
        s.pruned.insert(place);
    }
}

impl Walk<'_> {
    /// **What a statement's blocks over a solid's faces run over** (#994), as the walk expands the
    /// first: the statement as written, how many faces of which solid, and how many pairs and
    /// threes of them meet (each two of the three), read off the solid's `Meets` — the edges and
    /// corners `std.rounds`' words copy — or that its boundary does not say, so every two are
    /// taken to meet.  Said to whoever listens (`progress::Work::expand`), and in the E103 of an
    /// expansion past its limit.
    pub(super) fn tally(&self, p: &Pending, solid: &str, listed: &[String])
        -> (String, Option<usize>) {
        // the statement's first line, as written
        let text = self.prog.span_text(p.at).unwrap_or("").trim();
        let text = match text.split_once('\n') {
            Some((first, _)) => format!("{} …", first.trim_end()),
            None => text.to_string(),
        };
        let of = crate::program::public_path(solid);
        let n = listed.len();
        let faces = if n == 1 { "face".to_string() } else { format!("{n} faces") };
        let head = format!("`{text}` over {faces} of `{of}`");
        let meets = self.faces.given.get(solid).and_then(|g| {
            let read = g.read.as_ref().ok()?;
            let at = Self::copy_prefix(&self.pending_scope(p), p.st.id.0);
            Some(read.meets(g.layers.layer(&at, &[])))
        });
        // each face's neighbours among those listed, by place, where the boundary says of all
        let place: BTreeMap<&str, usize> = listed.iter().enumerate().map(|(k, f)| (f.as_str(), k))
            .collect();
        let near: Option<Vec<BTreeSet<usize>>> = meets.and_then(|m| listed.iter().map(|f| {
            Some(m.neighbours(f)?.iter().filter_map(|g| place.get(g.as_str()).copied()).collect())
        }).collect());
        let Some(near) = near else {
            let unasked = self.faces.given.get(solid)
                .is_some_and(|g| matches!(g.read, Err(crate::solid::faces::Unread::Swept)));
            return if unasked {
                // every two and every three: each ordered as a word reaches it
                (format!("{head}, which a sweep cuts and no condition has asked to be built, so \
                    which of them meet is not read and every two are taken to"), Some(n * (n - 1) * (n - 1)))
            } else {
                (format!("{head}, whose boundary is not built where the drawing stands, so which \
                    of them meet is read where it solves"), None)
            };
        };
        let mut pairs = 0;
        let mut threes = 0;
        for (y, ny) in near.iter().enumerate() {
            for &z in ny.range(y + 1..) {
                pairs += 1;
                threes += ny.range(z + 1..).filter(|w| near[z].contains(w)).count();
            }
        }
        let count = |k: usize, one: &str, many: &str| match k {
            1 => format!("1 {one}"),
            k => format!("{k} {many}"),
        };
        // each pair reached both ways, each three in its six orders, as `std.rounds`' words reach
        // them: the copies whose set will hold
        (format!("{head}, of which {} and {} meet each other",
                 count(pairs, "pair meets", "pairs meet"), count(threes, "three", "threes")),
         Some(2 * pairs + 6 * threes))
    }
}

/// The face `y` a condition asks `var meets y` (or `y meets var`) of, among the conditions it
/// joins by `and` — the first such, as the walk reads them — where `y` is not `var` itself.
pub(super) fn met_by<'c>(c: &'c crate::expr::Cond, var: &str) -> Option<&'c str> {
    use crate::expr::Cond;
    match c {
        Cond::And(a, b) => met_by(a, var).or_else(|| met_by(b, var)),
        Cond::Meets(x, y) if x == var && y != var => Some(y),
        Cond::Meets(x, y) if y == var && x != var => Some(x),
        _ => None,
    }
}

/// A name standing for a face while a set of faces asks its conditions of it (`Walk::make_set`),
/// as a block's copy calls its face by an alias.
#[derive(Clone, Copy)]
pub(super) struct Bound<'b> {
    pub name: &'b str,
    /// The face, by its absolute name.
    pub face: &'b str,
}

/// What a `when` or a set of faces asks of names that are not numbers (#267), answered by the walk as it stands
/// where the block is met: the aliases made so far — a face a copy runs over among them — read
/// only for the names a condition asks of (`resolve::Lazy`).
pub(super) struct Asked<'w, 'a> {
    walk: &'w Walk<'a>,
    scope: &'w Scope,
    /// The face a set asks its conditions of.
    bound: Option<Bound<'w>>,
    /// The scope the face a bound name stands for is read in: the root's.
    root: Scope,
    alias: super::resolve::Lazy<'w, 'a>,
    /// Every pair of faces `meets` read apart (#625): the solid, and each face by its name from it.
    pub(super) apart: std::cell::RefCell<Vec<(String, [String; 2], usize)>>,
    /// Whether every two faces are read as meeting: the condition asked again, to tell whether
    /// the pairs read apart are what left the block out.
    pub(super) every: std::cell::Cell<bool>,
    /// Every read of faces (#763), `meets`, `parallel` and a point `in` one alike, in the order asked.
    pub(super) reads: std::cell::RefCell<Vec<super::FaceRead>>,
    /// Every direction, and every point, asked of that the walk was not given.
    pub(super) wanted: std::cell::RefCell<Vec<String>>,
    /// Whether a set held a face against a direction of a solid whose boundary was not built
    /// where the drawing stood (#948): its E103 deferred, read again where it solves.
    pub(super) unread: std::cell::Cell<bool>,
    /// Each solid `meets` was asked of whose boundary is not built where the drawing stands, and
    /// why (#994): read again where it solves, and its statement not built if it is not there.
    pub(super) unbuilt: std::cell::RefCell<Vec<(String, String)>>,
    /// Whether the condition read a face at all — compared one with another, or asked whether
    /// two meet or how one lies (#962).
    pub(super) faced: std::cell::Cell<bool>,
    /// The first two faces of two solids `meets` was asked of (#961), refused.
    pub(super) across: std::cell::RefCell<Option<super::Across>>,
    /// The first set of faces asked for that is not made (#993).
    pub(super) unmade: std::cell::RefCell<Option<String>>,
    /// The first solid asked for whose faces are not named yet, and are to be.
    pub(super) unnamed: std::cell::RefCell<Option<String>>,
    /// The first solid a sweep cuts whose boundary a condition asked of and nothing had built: read
    /// in the next pass, and the condition asked again (#1974).
    pub(super) unbuilt_yet: std::cell::RefCell<Option<String>>,
    /// Whether the condition is the library's own, or a `when`'s, which asks of no face.
    library: bool,
    /// The first path past a set of faces asked for as faces, `a in skin.r` (#1890).
    pub(super) past_set: std::cell::RefCell<Option<PastSet>>,
    /// Each name an `every` gives a face, with the face by its absolute name, the innermost last.
    every_of: std::cell::RefCell<Vec<(String, String)>>,
    /// What each `every` of the set's conditions ranges over, as it is written, by place in
    /// `FaceState::every`: one list for every face the set asks of.
    over: &'w Overs,
}

/// A path past a set of faces, the scope it is read in, and why it names none
/// (`Walk::no_faces_past`).
pub(super) type PastSet = (Ref, Scope, (Code, String));

/// See `Asked::over`.
pub(super) type Overs = std::cell::RefCell<BTreeMap<String, usize>>;

/// The most aliases a walk may have made for `Asked` to hold each answer to the walk's whole table
/// under debug assertions: the documents of the suite, but not a body rounded all over, which the
/// table per question would make quadratic again.
const CHECKED: usize = 512;

impl<'w, 'a> Asked<'w, 'a> {
    pub(super) fn new(walk: &'w Walk<'a>, scope: &'w Scope, bound: Option<Bound<'w>>,
        over: &'w Overs, library: bool) -> Self {
        Asked {
            walk,
            library,
            unbuilt_yet: Default::default(),
            scope,
            bound,
            root: Scope::absolute(),
            alias: super::resolve::Lazy::new(walk),
            apart: Default::default(),
            every: Default::default(),
            reads: Default::default(),
            wanted: Default::default(),
            unread: Default::default(),
            unbuilt: Default::default(),
            faced: Default::default(),
            across: Default::default(),
            unmade: Default::default(),
            unnamed: Default::default(),
            past_set: Default::default(),
            every_of: Default::default(),
            over,
        }
    }

    /// The face whose absolute name is `abs`, as a read keeps it.
    fn at(&self, abs: &str) -> Option<super::FaceAt> {
        let (solid, face, path, listed) = self.face(abs)?;
        Some(super::FaceAt { name: abs.to_string(), solid: solid.to_string(), face: face.to_string(),
                             layer: listed.layers.layer(self.scope.prefix(), &[path]) })
    }

    /// What each name of `c` but `inner`, those an `every` binds, stands for.
    fn stood<'c>(&self, c: &'c crate::expr::Cond, inner: &mut Vec<&'c str>,
        out: &mut BTreeMap<String, super::every::Stands>) -> Option<()> {
        use super::{every::Stands, values::Names};
        use crate::expr::{Ast, Cmp, Cond};
        let mut one = |n: &str, among: bool, inner: &[&str]| {
            if inner.contains(&n) || out.contains_key(n) {
                return Some(());
            }
            let stands = self.stands(n);
            let what = match stands.as_deref().and_then(|s| self.at(s)) {
                Some(f) => Stands::Face(f),
                None if among => Stands::Faces(self.over(n).ok()?),
                None => Stands::Drawn(stands?),
            };
            out.insert(n.to_string(), what);
            Some(())
        };
        match c {
            Cond::And(a, b) | Cond::Or(a, b) => {
                self.stood(a, inner, out)?;
                self.stood(b, inner, out)
            }
            Cond::Not(a) => self.stood(a, inner, out),
            Cond::Every { name, of, cond, .. } => {
                // (what it ranges over is a list, though it hold one face)
                out.insert(of.clone(), Stands::Faces(self.over(of).ok()?));
                inner.push(name);
                let all = self.stood(cond, inner, out);
                inner.pop();
                all
            }
            Cond::Cmp(Cmp::Eq | Cmp::Ne, Ast::Var(x), Ast::Var(y)) | Cond::Meets(x, y)
            | Cond::Along(_, x, y) => {
                one(x, false, inner)?;
                one(y, false, inner)
            }
            Cond::In(x, y) => {
                one(x, false, inner)?;
                one(y, true, inner)
            }
            Cond::Cmp(..) => c.measures().iter().try_for_each(|(_, of)| one(&of[0], false, inner)),
        }
    }

    /// The solid a face is listed by, its name from that solid and its path, by what the face
    /// stands for (`disc.opening.rim`): the faces the elaborator gave the walk.
    fn face<'s>(&'s self, abs: &'s str)
        -> Option<(&'s str, &'s str, &'s crate::solid::faces::FacePath, &'s super::Listed)> {
        self.walk.face(abs)
    }

    /// Why solid `solid`'s faces are not read, its boundary not built where the drawing stands: one
    /// the seeds do not build may be built where the drawing solves, so it is read again there and
    /// said only if it is not built there either (#948).
    fn unnamed(&self, solid: &str) -> String {
        if !crate::solid::EVALUATES {
            return crate::solid::UNEVALUATED.into();
        }
        self.unread.set(true);
        let why = match self.walk.faces.given.get(solid).map(|g| &g.read) {
            // (the refusal is led by the body whose faces were read, named here already)
            Some(Err(crate::solid::faces::Unread::Unbuilt(why) | crate::solid::faces::Unread::Uncut(why))) => {
                format!(": {}", why.strip_prefix(&format!("`{solid}`'s faces: ")).unwrap_or(why))
            }
            _ => String::new(),
        };
        format!("`{}`'s faces are not read where they are named: its boundary is not built where \
                 the drawing stands, seeded or solved{why}", crate::program::public_path(solid))
    }

    /// Why face `face` of the faces `read` in layer `layer` is told of by nothing: the boundary has it under
    /// no name of its own (#1979).  As of a boundary the seeds do not build (`unnamed`), it is read again
    /// where the drawing solves and said only if it is so there: a tool that does not roll yet where the
    /// drawing is seeded cuts one surface, and its own sides where it does.
    fn nameless(&self, read: &crate::solid::faces::Layered, layer: usize, face: &str) -> Option<String> {
        let of = read.faces(layer).unnamed(face)?;
        self.unread.set(true);
        Some(crate::solid::faces::nameless(of))
    }

    /// **Whether what is asked of `solid`'s boundary waits for it to be built** (#1974): it is a body a
    /// sweep cuts, which naming its faces left unbuilt (`Unread::Swept`).  A set's condition asks for
    /// it, and is asked again once it is (`ask_faces`, `Expansion::faces_asked`); a claim's is judged
    /// where the drawing solves, and asks for nothing here.  What a word of the library asks is no such
    /// question: a round makes its copies for every two faces, and takes an edge where there is one.
    fn waits(&self, solid: &str, listed: &super::Listed) -> bool {
        if self.library || !matches!(listed.read, Err(crate::solid::faces::Unread::Swept)) {
            return false;
        }
        if !self.walk.faces.claiming {
            self.unbuilt_yet.borrow_mut().get_or_insert_with(|| solid.to_string());
        }
        true
    }

    /// `waits`, of whether the face `me` is one of `others` by another name: only two operands' faces
    /// are flush, so one of its own operand's is another without the body built to say so.
    fn waits_flush<'f>(&self, me: &str, others: impl IntoIterator<Item = &'f str>) {
        let Some((solid, _, path, listed)) = self.face(me) else { return };
        if others.into_iter().any(|o| self.face(o).is_some_and(|(s, _, p, _)| s == solid && p.route != path.route)) {
            self.waits(solid, listed);
        }
    }

    /// An answer kept for a condition that waits (`waits`).
    fn placeholder(&self, held: bool) -> bool {
        self.reads.borrow_mut().push(super::FaceRead::Fixed(held));
        held
    }

    /// Why `r`, asked for as faces, names none where it is a path past the set of faces `abs`:
    /// kept, and the condition not decided.
    fn past_a_set(&self, r: &Ref, sc: &Scope, abs: &str, rest: &[String])
        -> Option<(Code, String)> {
        let why = self.walk.no_faces_past(abs, rest)?;
        self.past_set.borrow_mut().get_or_insert_with(|| (r.clone(), sc.clone(), why.clone()));
        Some(why)
    }

    /// `ask` of `name`, through the aliases read lazily.
    fn ask<T: PartialEq + std::fmt::Debug>(&self, name: &str,
        ask: impl Fn(&Ref, &Scope, &dyn super::resolve::Aliases) -> T) -> T {
        let every = self.every_of.borrow();
        let every = every.iter().rev().find_map(|(b, face)| match name.strip_prefix(b.as_str())? {
            rest if rest.is_empty() || rest.starts_with('.') => Some(format!("{face}{rest}")),
            _ => None,
        }).map(|face| (face, &self.root));
        // a set's own name for the face it asks of is that face, whatever else is called so
        let own = every.or_else(|| self.bound.as_ref().and_then(|b| match name
            .strip_prefix(b.name)? {
            rest if rest.is_empty() || rest.starts_with('.') => {
                Some((format!("{}{rest}", b.face), &self.root))
            }
            _ => None,
        }));
        // an index may stand in a name as written (`tops[1]`), read as any reference's is
        let (r, sc) = match &own {
            Some((face, sc)) => (Ref::dotted(face, Span::default()), *sc),
            None => (Ref::indexed(name, Span::default()), self.scope),
        };
        let found = ask(&r, sc, &self.alias);
        if cfg!(debug_assertions) && self.walk.aliases.len() <= CHECKED {
            assert_eq!(found, ask(&r, sc, &self.walk.alias_table()), "`{name}`");
        }
        found
    }
}

impl super::every::Pose for Walk<'_> {
    fn solid(&self, name: &str) -> Option<&crate::solid::faces::Layered> {
        self.faces.given.get(name)?.read.as_ref().ok()
    }

    fn drawn(&self, name: &str) -> Option<super::Drawn> { self.faces.directions.get(name).copied() }
}

impl super::values::Names for Asked<'_, '_> {
    fn stands(&self, name: &str) -> Option<String> {
        let stands = self.ask(name, |r, sc, alias| self.walk.stands_for(r, sc, alias));
        // a face compared with another (`b != a`) is a face read (#962)
        if !self.faced.get() && stands.as_deref().is_some_and(|s| self.face(s).is_some()) {
            self.faced.set(true);
        }
        stands
    }

    fn one_face(&self, a: &str, b: &str) -> bool {
        let one = self.walk.one_face(a, b, self.scope.prefix());
        if !one { self.waits_flush(a, [b]); }
        one
    }

    fn faces(&self, name: &str) -> Option<Vec<String>> {
        self.ask(name, |r, sc, alias| self.walk.faces_named(r, sc, alias))
    }

    fn among(&self, me: &str, name: &str) -> Option<bool> {
        self.ask(name, |r, sc, alias| {
            let among = self.walk.among(me, r, sc, alias);
            if among == Some(false) {
                let of = self.walk.faces_named(r, sc, alias).unwrap_or_default();
                self.waits_flush(me, of.iter().map(String::as_str));
            }
            if among.is_none() {
                let set = self.walk.look(alias).find(r, sc)
                    .filter(|(abs, rest)| self.walk.is_face_set(abs)
                        && self.past_a_set(r, sc, abs, rest).is_none())
                    .map(|(abs, _)| abs);
                let mut unmade = self.unmade.borrow_mut();
                *unmade = unmade.take().or(set);
            }
            among
        })
    }

    fn no_face(&self, name: &str) -> Option<(Code, String)> {
        self.ask(name, |r, sc, alias| {
            let (abs, rest) = self.walk.look(alias).find(r, sc)?;
            self.walk.listing(&abs, &rest, sc.prefix())?.nothing
        })
    }

    /// Faces of one solid by its `Meets`, read where the drawing is seeded; of one whose boundary
    /// does not say, as meeting.  Faces of two solids are refused (#961): an edge is where two
    /// faces of one body meet, and the elaborator says so where it knows which bodies hold both
    /// (`Across`).
    fn meets(&self, a: &str, b: &str) -> Option<Result<bool, String>> {
        let ((solid, ra, pa, listed), (other, rb, pb, _)) = (self.face(a)?, self.face(b)?);
        self.faced.set(true);
        if solid != other {
            let across = super::Across {
                faces: [(solid.to_string(), ra.to_string()), (other.to_string(), rb.to_string())],
                at: self.walk.faces.at,
            };
            self.across.borrow_mut().get_or_insert(across);
            return Some(Err(format!("`{}` and `{}` are not one body",
                crate::program::public_path(solid), crate::program::public_path(other))));
        }
        if self.waits(solid, listed) {
            return Some(Ok(self.placeholder(true)));
        }
        let read = |r| self.reads.borrow_mut().push(r);
        let layered = match &listed.read {
            Ok(layered) if !self.every.get() => layered,
            // (a body a sweep cuts, asked for and not built, is refused at the condition, #1974)
            Err(crate::solid::faces::Unread::Uncut(_)) if !self.library => {
                return Some(Err(self.unnamed(solid)));
            }
            // a boundary the seeds do not build says nothing of which faces meet (#994), and taken
            // to meet, every two and three of a body's faces would make a copy, a body of a few
            // dozen faces running to `MAX_FLAT`.  None meet: the statement is read again where
            // the drawing solves, as a face held along a direction is (#948), and where the body
            // is not built there either, it is not built, as built on that body
            // (`program::refused`)
            Err(crate::solid::faces::Unread::Unbuilt(why) | crate::solid::faces::Unread::Uncut(why))
                if !self.every.get() => {
                let unbuilt = (solid.to_string(), why.clone());
                let mut said = self.unbuilt.borrow_mut();
                if !said.contains(&unbuilt) {
                    said.push(unbuilt);
                }
                read(super::FaceRead::Fixed(false));
                return Some(Ok(false));
            }
            // a word of the library over a body a sweep cuts that no condition has asked to be built
            // (#1974): its faces are taken to meet, and a round of two that do not takes nothing —
            // which do is read off the boundary the rounds are built on, to say of a statement over
            // them that it selects no edge (W120, #1979)
            Err(crate::solid::faces::Unread::Swept) => {
                read(super::FaceRead::Taken { solid: solid.to_string(), faces: [ra.to_string(), rb.to_string()],
                    layer: listed.layers.layer(self.scope.prefix(), &[pa, pb]) });
                return Some(Ok(true));
            }
            _ => {
                read(super::FaceRead::Fixed(true));
                return Some(Ok(true));
            }
        };
        // in the layer the block's use reads the body in (#879): a round's own faces meet
        // where it reads them, whatever a round standing over it has since made of their edge
        let layer = listed.layers.layer(self.scope.prefix(), &[pa, pb]);
        // (a round of a face the boundary has under no name of its own says so itself, W120)
        if !self.library {
            if let Some(why) = [ra, rb].into_iter().find_map(|f| self.nameless(layered, layer, f)) {
                return Some(Err(why));
            }
        }
        let met = layered.meets(layer).meets(ra, rb);
        let faces = [ra.to_string(), rb.to_string()];
        if !met {
            self.apart.borrow_mut().push((solid.to_string(), faces.clone(), layer));
        }
        read(super::FaceRead::Meets { solid: solid.to_string(), faces, layer, held: met });
        Some(Ok(met))
    }

    /// A face by its solid's `Lays`, read where the drawing is seeded, against a direction drawn
    /// as it stands there (`Directions`, one not given wanted); each answer kept.
    fn along(&self, along: crate::expr::Along, face: &str, line: &str)
        -> Option<Result<bool, String>> {
        let (solid, rest, path, listed) = self.face(face)?;
        self.faced.set(true);
        let Some(&super::Drawn::Direction(d)) = self.walk.faces.directions.get(line) else {
            self.wanted.borrow_mut().push(line.to_string());
            return Some(Err(format!(
                "`{}` is no direction drawn: hold a face against an axis (`std.z`), a line or a \
                 frame's axis", crate::program::public_path(line)
            )));
        };
        if self.waits(solid, listed) {
            return Some(Ok(self.placeholder(true)));
        }
        let layered = match &listed.read {
            Ok(layered) => layered,
            Err(_) => return Some(Err(self.unnamed(solid))),
        };
        let layer = listed.layers.layer(self.scope.prefix(), &[path]);
        if let Some(why) = self.nameless(layered, layer, rest) { return Some(Err(why)) }
        let held = layered.lays(layer).holds(rest, along, d)?;
        if let Ok(held) = held {
            self.reads.borrow_mut().push(super::FaceRead::Along(super::AlongRead {
                solid: solid.to_string(), face: rest.to_string(), layer, along,
                line: line.to_string(), held,
            }));
        }
        Some(held)
    }

    /// A point drawn, as it stands where the faces are named, by its solid's faces there; each
    /// answer kept.
    fn through(&self, point: &str, face: &str) -> Option<Result<bool, String>> {
        let (solid, rest, path, listed) = self.face(face)?;
        if self.face(point).is_some() {
            return None;
        }
        self.faced.set(true);
        let Some(&super::Drawn::Point(p)) = self.walk.faces.directions.get(point) else {
            self.wanted.borrow_mut().push(point.to_string());
            return Some(Err(format!("`{}` is no point drawn", crate::program::public_path(point))));
        };
        if self.waits(solid, listed) {
            return Some(Ok(self.placeholder(true)));
        }
        let layered = match &listed.read {
            Ok(layered) => layered,
            Err(_) => return Some(Err(self.unnamed(solid))),
        };
        let layer = listed.layers.layer(self.scope.prefix(), &[path]);
        if let Some(why) = self.nameless(layered, layer, rest) { return Some(Err(why)) }
        let held = layered.faces(layer).through(rest, p)?;
        if let Ok(held) = held {
            self.reads.borrow_mut().push(super::FaceRead::Through(super::ThroughRead {
                solid: solid.to_string(), face: rest.to_string(), layer,
                point: point.to_string(), held,
            }));
        }
        Some(held)
    }

    /// Each face measured in the layer its solid is read in there, as a direction and a point are
    /// asked of one; the comparison kept with its answer.
    fn measured(&self, cond: &crate::expr::Cond, of: &[(String, String)])
        -> Option<Result<bool, (Code, String)>> {
        let mut faces = Vec::new();
        let mut waits = false;
        for (name, stands) in of {
            let (solid, rest, path, listed) = self.face(stands)?;
            self.faced.set(true);
            if self.waits(solid, listed) {
                waits = true;
                continue;
            }
            if listed.read.is_err() {
                return Some(Err((Code::E103, self.unnamed(solid))));
            }
            faces.push(super::FaceAt {
                name: name.clone(), solid: solid.to_string(), face: rest.to_string(),
                layer: listed.layers.layer(self.scope.prefix(), &[path]),
            });
        }
        if waits {
            // (its dimensions are wrong whatever a face comes to)
            let held = super::MeasuredRead::decide(cond, &|_, _| Ok(None));
            return Some(held.map(|held| self.placeholder(held)).map_err(|e| (Code::E103, e.message)));
        }
        let held = super::MeasuredRead::decide(cond, &|m, name| {
            let at = faces.iter().find(|f| f.name == name).ok_or("no face")?;
            let layered = self.walk.faces.given.get(&at.solid).and_then(|g| g.read.as_ref().ok());
            // (one without a name of its own is read again where the drawing solves)
            layered.and_then(|l| self.nameless(l, at.layer, &at.face));
            layered.and_then(|l| l.faces(at.layer).measures(&at.face, m)).ok_or("no face")?
                .map_err(|why| format!("`{}` is of the face `{name}`, and {why}",
                                       m.text(&[name.to_string()])))
        });
        Some(held.map_err(|e| (Code::E103, e.message)).inspect(|&held| {
            self.reads.borrow_mut().push(super::FaceRead::Measured(super::MeasuredRead {
                cond: cond.clone(), faces, held,
            }));
        }))
    }

    fn over(&self, of: &str) -> Result<usize, (Code, String)> {
        if let Some(&k) = self.over.borrow().get(of) {
            return Ok(k);
        }
        let refuse = |why: String| (Code::E103, format!("`every … in {of}` asks of the faces of a \
            solid, of a path or of a set of faces, and {why}"));
        if let Some(face) = self.past(of) {
            return Err(refuse(format!("`{of}` is a path past the face `{face}`")));
        }
        let found = self.ask(of, |r, sc, alias| {
            let look = self.walk.look(alias);
            let Some((abs, rest)) = look.find(r, sc) else { return Err(look.missing(r, sc)) };
            if let Some(why) = self.past_a_set(r, sc, &abs, &rest) {
                return Err(why);
            }
            let listing = self.walk.listing(&abs, &rest, sc.prefix());
            // a path that names no face, misspelled, would hold of none: said as a set of it is
            if let Some((code, why)) = listing.as_ref().and_then(|l| l.nothing.clone()) {
                return Err((code, format!("no face to ask in `{of}`: {why}")));
            }
            Ok((listing.map(|l| {
                l.faces.iter().map(|f| format!("{}.{f}", l.solid)).collect::<Vec<_>>()
            }), abs))
        });
        let (faces, abs) = found?;
        let Some(faces) = faces else {
            return Err(refuse(if self.walk.is_face_set(&abs) {
                self.unmade.borrow_mut().get_or_insert(abs);
                format!("`{of}` is not made")
            } else if self.walk.names_solid(&abs) {
                self.unnamed.borrow_mut().get_or_insert(abs);
                format!("the faces of `{of}` are not named")
            } else {
                format!("`{of}` is no such set")
            }));
        };
        self.faced.set(true);
        let list = super::every::List::new(faces.iter().filter_map(|f| self.at(f)).collect());
        let mut lists = self.walk.faces.every.borrow_mut();
        let k = lists.iter().position(|l| *l == list).unwrap_or(lists.len());
        if k == lists.len() {
            lists.push(list);
        }
        self.over.borrow_mut().insert(of.to_string(), k);
        Ok(k)
    }

    fn bound_to(&self, name: &str, over: usize, k: usize, ask: &mut dyn FnMut()) {
        // (over no face, asked of the set's own; a claim's has none, and nothing to ask)
        let Some(face) = self.walk.faces.every.borrow()[over].faces.get(k).map(|f| f.name.clone())
            .or_else(|| self.bound.as_ref().map(|b| b.face.to_string())) else { return };
        let (reads, apart) = (self.reads.borrow().len(), self.apart.borrow().len());
        self.every_of.borrow_mut().push((name.to_string(), face));
        ask();
        self.every_of.borrow_mut().pop();
        self.reads.borrow_mut().truncate(reads);
        self.apart.borrow_mut().truncate(apart);
    }

    fn is_bound(&self, name: &str) -> bool {
        self.bound.as_ref().is_some_and(|b| b.name == name)
            || self.every_of.borrow().iter().any(|(n, _)| n == name)
    }

    fn every(&self, text: &str, bound: &str, over: usize, cond: &crate::expr::Cond) -> Option<bool> {
        // inside another it is that one's to read, which keeps the whole
        let mut names = BTreeMap::new();
        self.stood(cond, &mut vec![bound], &mut names)?;
        let on = match &self.bound {
            Some(b) => Some(self.at(b.face)?),
            None => None,
        };
        let mut read = super::every::EveryRead {
            text: text.to_string(), bound: bound.to_string(), over, cond: cond.clone(), names, on,
            broke: None,
        };
        if read.on.is_some() {
            let solids: Vec<String> = read.solids(&self.walk.faces.every.borrow()).into_iter().map(String::from).collect();
            if solids.iter().any(|s| self.walk.faces.given.get(s).is_some_and(|l| self.waits(s, l))) {
                return Some(self.placeholder(true));
            }
        }
        // (one claimed is judged where the drawing solves, however it stands here)
        read.broke = match read.decide(&self.walk.faces.every.borrow(), self.walk) {
            Ok(broke) => broke,
            Err(_) if read.on.is_none() => None,
            Err(_) => return None,
        };
        let held = read.broke.is_none();
        self.reads.borrow_mut().push(super::FaceRead::Every(read));
        Some(held)
    }

    fn count(&self, over: usize) -> usize { self.walk.faces.every.borrow()[over].faces.len() }

    fn fixed(&self, held: bool) { self.reads.borrow_mut().push(super::FaceRead::Fixed(held)); }

    fn past(&self, name: &str) -> Option<String> {
        let past = self.ask(name, |r, sc, alias| self.walk.past_a_face(r, sc, alias))?;
        // a set's own name for its face is what it is said by, as an `every`'s is
        if let Some((n, _)) = self.every_of.borrow().iter().rev().find(|(_, face)| *face == past) {
            return Some(n.clone());
        }
        Some(match &self.bound {
            Some(b) if past == b.face => b.name.to_string(),
            _ => past,
        })
    }

    fn running(&self, name: &str) -> bool {
        self.walk.held.names.contains_key(name)
    }
}

/// `probe word set`, stated by the walk at `at`: how a probe has its set applied to it.
fn applied(probe: &str, set: Ref, word: &str, at: Span) -> crate::syntax::Relation {
    let written = crate::syntax::Written {
        word: Name { text: word.to_string(), span: set.span },
        fixity: crate::constraints::Fixity::Infix,
        ops: vec![Ref::new(probe), set],
        args: Vec::new(),
        span: at,
        rates: Vec::new(),
        lowered: crate::syntax::Lowered::No,
    };
    crate::syntax::Relation::of(crate::syntax::RelationForm::Written(written))
}

/// The numbers in force, and each declared parameter they do not give where the drawing stands,
/// its interval's start (#391 S4): what a seed reads of a parameter a formal's text brought into
/// a body that never names it.
struct Home<'v> {
    vals: &'v dyn Table,
    held: &'v BTreeMap<String, (crate::units::Dim, f64)>,
    parameters: &'v BTreeMap<String, crate::model::Running>,
}

impl Home<'_> {
    fn home(&self, name: &str) -> Option<Aff> {
        let held = self.held.get(name).filter(|_| self.parameters.contains_key(name));
        held.filter(|_| !self.vals.has(name)).map(|&(dim, v)| Aff::of_dim(v, dim))
    }
}

impl expr::Env for Home<'_> {
    fn value(&self, name: &str) -> Option<Aff> {
        self.vals.value(name).or_else(|| self.home(name))
    }
}

impl Table for Home<'_> {
    fn has(&self, name: &str) -> bool {
        self.vals.has(name) || self.home(name).is_some()
    }

    fn binds(&self, unknown: &str) -> bool {
        self.vals.binds(unknown)
    }

    fn under(&self, prefix: &str) -> BTreeMap<String, Aff> {
        self.vals.under(prefix)
    }

    fn failed(&self, name: &str) -> bool {
        self.vals.failed(name)
    }
}

/// The numbers in force as a seed reads them (`settle_seeds`): a value affine in an unknown of
/// the drawing at where that unknown starts — its own seed, or where a face family's station
/// stands, else zero — and each running number where its station stands.  Asked name by name
/// and never built: a table of them per declaration is a copy of the root's per declaration,
/// quadratic in the assembly as soon as one number in it is free (#405).
struct Seeded<'v> {
    vals: &'v Vals,
    unknowns: &'v BTreeMap<String, crate::model::Declared>,
    held: &'v BTreeMap<String, (crate::units::Dim, f64)>,
}

impl Seeded<'_> {
    fn seeded(&self, value: &Aff) -> Aff {
        let start = |n: &String| {
            self.unknowns.get(n).and_then(|d| d.seed).or_else(|| self.held.get(n).map(|&(_, v)| v))
        };
        let seed = value.free.as_ref().and_then(start);
        Aff::of_dim(value.at(seed.unwrap_or(0.0)), value.dim)
    }
}

impl expr::Env for Seeded<'_> {
    fn value(&self, name: &str) -> Option<Aff> {
        match self.held.get(name) {
            Some(&(dim, v)) => Some(Aff::of_dim(v, dim)),
            None => self.vals.get(name).map(|v| self.seeded(v)),
        }
    }
}

impl Table for Seeded<'_> {
    fn has(&self, name: &str) -> bool {
        self.held.contains_key(name) || self.vals.contains_key(name)
    }

    /// Every value here is a number.
    fn binds(&self, _unknown: &str) -> bool {
        false
    }

    fn under(&self, prefix: &str) -> BTreeMap<String, Aff> {
        let mut out: BTreeMap<String, Aff> =
            self.vals.under(prefix).into_iter().map(|(k, v)| (k, self.seeded(&v))).collect();
        let held = super::table::prefixed(self.held, prefix);
        out.extend(held.map(|(k, &(dim, v))| (k.clone(), Aff::of_dim(v, dim))));
        out
    }

    fn failed(&self, name: &str) -> bool {
        self.vals.failed(name)
    }
}

/// A count's number, which has no unit.
pub(super) fn plain((v, dim): (f64, crate::units::Dim)) -> Result<f64, String> {
    dim.is_scalar().then_some(v)
        .ok_or_else(|| format!("a count is a plain number, and this is {}", dim.name()))
}

/// The text of what a call gives, where it reads the bare name `name`: one worked out by it, or a
/// group with a member that is.
fn reading(value: &crate::syntax::InstVal, name: &str) -> Option<String> {
    use crate::syntax::InstVal;
    match value {
        InstVal::Ref(r) => (r.path.is_empty() && r.root.text == name).then(|| name.to_string()),
        InstVal::Expr(t) | InstVal::Hint(t, _) => crate::expr::names_in(t).iter()
            .any(|n| n.call.is_none() && &t[n.lo..n.hi] == name).then(|| t.trim().to_string()),
        InstVal::Group(l) => l.iter().find_map(|a| reading(&a.value, name)),
    }
}
