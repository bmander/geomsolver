//! Component argument binding, instance validation and module parameter environments.

use super::*;

impl<'a> Walk<'a> {
    /// The open joint's weld, stated per pair of copies: the shared boundary point's name is
    /// written into one side's child slot, exactly as an in-chain `thread` writes it (#38).
    ///
    /// Which side takes the name follows `thread`'s own doctrine.  A side that *declared* its
    /// boundary named the point, so the other side's slot is filled; where neither did, the
    /// **later-built** side's slot takes the earlier side's minted dotted name, because a slot
    /// resolves through what is already built (`follow_building` refuses a reach into an
    /// entity that is not) and build order is per kind, then flat statement order — across the
    /// copies, `(kind, copy, statement)`.  That is `builds_first` generalized: for an ordinary
    /// pair the next copy builds later, and at a cycle's wrap the first copy built long ago,
    /// so the seam is spelled `prev.…` looking back or `next.…` looking forward and no pair
    /// references a point that does not yet exist.
    pub(super) fn weld(
        &mut self,
        j: &OpenJoint,
        kind: BlockKind,
        block_prefix: &str,
        n: usize,
        ranges: &[(usize, usize)],
    ) {
        // a round's arc joins the two copies itself, and welds nothing (#576)
        if j.round {
            return;
        }
        let pairs = if kind.wraps() { n } else { n.saturating_sub(1) };
        for i in 0..pairs {
            let k = (i + 1) % n;
            // the side whose slot takes the shared point's name: the side that declared its
            // boundary named it, so the other is filled — and where neither did, the mint
            // goes on the side built first, so the fill goes on the other
            let fill_first = match j.named {
                OpenNamed::First => false,
                OpenNamed::Last => true,
                OpenNamed::Neither => {
                    (build_rank(j.last.kind), i, j.last.stmt.0)
                        < (build_rank(j.first.kind), k, j.first.stmt.0)
                }
            };
            let (side, copy, from, root) = if fill_first {
                (&j.first, k, &j.last, "prev")
            } else {
                (&j.last, i, &j.first, "next")
            };
            let r = under_root(root, &from.boundary, j.span);
            self.fill(ranges[copy], side, r, block_prefix, copy, n);
        }
    }

    /// Write the shared point's name into the emitted clone of one side's declaration, and
    /// give the clone's scope the block's own `cyc`, so `next`/`prev` resolve there whatever
    /// the block's kind — the weld is the block's statement, not one the body wrote.
    pub(super) fn fill(
        &mut self,
        range: (usize, usize),
        side: &OpenSide,
        r: Ref,
        block_prefix: &str,
        copy: usize,
        n: usize,
    ) {
        for idx in range.0..range.1 {
            let (stmt, _, sc) = &mut self.out[idx];
            if stmt.id != side.stmt {
                continue;
            }
            if let StmtKind::Decl(d) = &mut stmt.kind {
                if let Some(slot) = d.children.get_mut(side.slot) {
                    *slot = vec![Kid::Ref(r)];
                }
                // a wrapping kind's scope carries the block's `cyc` already; a repeat's does
                // not, and the fill just written needs `lookup`'s `next`/`prev` arm.  The
                // grant is per-statement, so in a repeat this one welded declaration's *own*
                // refs would resolve `next` too — the E020 rule bent for exactly the
                // statements the weld touches, since resolution has no narrower scope to
                // give one reference.
                if sc.block.cyc.is_none() {
                    sc.block.cyc = Some(Cyc { prefix: block_prefix.to_string(), k: copy, n });
                }
            }
            return;
        }
    }

    /// Whether a group or a set `inst` is given, written under `prefix`, is known to be none
    /// (`Checks::void`): the instance's body is not walked.
    pub(super) fn is_void(&self, inst: &crate::syntax::Instance, prefix: &str) -> bool {
        let at = format!("{prefix}{}.", inst.name.text);
        // a formal of its own, and none of an instance its body writes (`p.a.d`)
        self.checks.void.range(at.clone()..).take_while(|k| k.starts_with(&at))
            .any(|k| !k[at.len()..].contains('.'))
    }

    /// Find the component an instance names and bind its arguments, recording the instance
    /// (`InstanceInfo`) for the curves that may be written over it.  Returns the component, what
    /// it was given, and the instance's absolute prefix; `None`, reported, when there is no such
    /// component.
    pub(super) fn bind_instance(
        &mut self,
        inst: &crate::syntax::Instance,
        scope: &Scope,
        vals: &Vals,
        drawn: bool,
    ) -> Option<(&'a Component, BTreeMap<String, Aff>, BTreeMap<String, String>, String)> {
        let index = match self.prog.resolve_component(&inst.component.text, scope.module) {
            Ok(i) => i,
            Err(m) => {
                self.err(Code::E103, inst.component.span, m);
                return None;
            }
        };
        let comp = &self.prog.components[index];
        if self.called.insert(inst.span) {
            self.check_call(comp, inst);
        }
        let (sub_vals, sides) = self.bind(comp, inst, scope, vals);
        let key = format!("{}{}.", scope.prefix(), inst.name.text);
        let document = self.file_numbers(None);
        self.instances.push(InstanceInfo {
            document,
            prefix: key.clone(),
            component: inst.component.text.clone(),
            comp: index,
            ents: comp
                .formals
                .iter()
                .filter(|f| matches!(f.ty, Ty::Ent(_) | Ty::Path))
                .map(|f| (f.name.text.clone(), None))
                .collect(),
            values: sub_vals.clone(),
            handed: formals_of(comp, inst).into_iter().filter_map(|(f, a)| {
                let name = &f.filter(|f| f.ty.number())?.name.text;
                let itself = match &a.value {
                    crate::syntax::InstVal::Expr(t) => crate::expr::bare(t) == *name,
                    crate::syntax::InstVal::Ref(r) => ref_text(r) == *name,
                    _ => false,
                };
                itself.then(|| name.clone())
            }).collect(),
            drawn,
            path: Vec::new(),
            binding: None,
            mirror: inst.mirror.as_ref().and_then(|m| Some(Mirroring {
                axis: m.axis()?,
                span: m.span,
                given: inst.args.iter()
                    .find(|a| !matches!(a.value, crate::syntax::InstVal::Expr(_)))
                    .map(|a| a.span),
            })),
        });
        Some((comp, sub_vals, sides, key))
    }

    /// The numeric formals of the instance under `key` whose arguments were refused.
    pub(super) fn unread_formals(&self, comp: &Component, key: &str) -> Vec<String> {
        if self.checks.refused_formals.is_empty() {
            return Vec::new();
        }
        comp.formals.iter().filter(|f| f.ty.number()).map(|f| f.name.text.clone())
            .filter(|f| self.checks.refused_formals.contains(&format!("{key}{f}"))).collect()
    }

    /// The formal `abs` given what its call was refused for, said at its argument (#1854): a number
    /// no unknown of the drawing, an entity nothing (#1970), and quiet where the body or anything
    /// outside it reads it.
    fn refuse(&mut self, abs: String) {
        self.checks.unworked.insert(abs.clone());
        self.checks.refused_formals.insert(abs);
    }

    /// Refuse an argument a long formal list would silently take for another (§4.1).
    ///
    /// Positional binding is a count, and a count is exactly what a reader of a call cannot see:
    /// four times in one drawing an argument written after a labelled one landed on the formal
    /// beside the one it was meant for, and each time what came back was a complaint about
    /// something else — `views` is not a number, `n` is Scalar and this is Angle, a hexagon whose
    /// `phase` had arrived as its side count.  So the count is allowed only where the eye can
    /// check it: **the entities, in order, before every label**, which is how an instance names
    /// what it is written over — and every *number* carries the formal's name, which is the half
    /// a long list gets wrong.  Neither refusal is about a value, so both are asked of the text
    /// once, before anything is bound.
    fn check_call(&mut self, comp: &Component, inst: &crate::syntax::Instance) {
        use crate::syntax::Ty;
        // a point formal is drawn in a plane formal of the same component
        for f in &comp.formals {
            let Some(w) = &f.within else { continue };
            let plane = Ty::Ent(crate::model::EntKind::Frame);
            if !comp.formals.iter().any(|g| g.name.text == w.text && g.ty == plane) {
                self.err(Code::E103, inst.span, format!(
                    "`{}` is drawn in `{}`, which is no `plane` formal of `{}`",
                    f.name.text, w.text, inst.component.text));
            }
        }
        let mut labelled: Option<&str> = None;
        let mut positional = 0usize;
        let mut given = BTreeSet::new();
        for a in &inst.args {
            let formal_name = a.label.as_ref().map(|l| l.text.as_str())
                .or_else(|| comp.formals.get(positional).map(|f| f.name.text.as_str()));
            if let Some(name) = formal_name.filter(|_| labelled.is_none() || a.label.is_some()) {
                if !given.insert(name) {
                    self.err(Code::E103, a.span, format!("argument `{name}` is given twice"));
                }
            }
            if let Some(l) = &a.label {
                labelled.get_or_insert(l.text.as_str());
                continue;
            }
            let formal = comp.formals.get(positional);
            positional += 1;
            // past the end of the list is `bind`'s to report — it is no such parameter, whatever
            // the argument is written as
            let said = if let Some(prev) = labelled {
                format!(
                    "a positional argument after `{prev}:` — an instance gives the entities by \
                     position, in order, and everything past the first label carries one too \
                     (§4.1)"
                )
            } else if let Some(f) =
                formal.filter(|f| !matches!(f.ty, Ty::Ent(_) | Ty::Path | Ty::Group | Ty::Set))
            {
                format!(
                    "`{0}` is a number, and a number is given by label: write `{0}: …` (§4.1)",
                    f.name.text
                )
            } else {
                continue;
            };
            self.err(Code::E004, a.span, said);
        }
    }

    /// **A group written where a `group` formal takes it** (#594), `Disc({r: 5mm, h: 2mm})`:
    /// defined under `at`, a key no source writes, as `at := {…}` would be where the call is
    /// written — a member naming geometry an alias read in the caller's scope, one naming a
    /// group carrying that group's numbers, and one written in place a group under it.  It is
    /// then handed on as a group named is, so an interface typing the formal judges it as it
    /// would one.  Its numbers, worked out over the caller's, are returned under `read_as`, the
    /// formal's name, which is how what it lacks is said.
    fn group_literal(
        &mut self,
        at: &str,
        read_as: &str,
        fields: &[crate::syntax::InstArg],
        scope: &Scope,
        vals: &Vals,
    ) -> Vals {
        use crate::syntax::InstVal;
        let mut numbers: BTreeMap<String, Aff> = BTreeMap::new();
        self.names.insert(at.to_string());
        self.group_names.insert(at.to_string());
        let mut members = Vec::new();
        super::values::members_of(at, fields, &mut members);
        let mut seen: BTreeSet<String> = BTreeSet::new();
        for (name, label, field) in members {
            if !seen.insert(name.clone()) {
                self.err(Code::E001, label.span, format!("`{}` is given twice", label.text));
                continue;
            }
            match &field.value {
                InstVal::Group(_) => {
                    self.names.insert(name.clone());
                    self.group_names.insert(name);
                }
                InstVal::Expr(t) => match super::values::value_minted(t, vals, self.units, &name) {
                    Ok(v) => {
                        self.limited(&v);
                        numbers.insert(name, v);
                    }
                    Err(e) => {
                        let said = Diag::new(Code::E103, field.span, None,
                                             format!("`{}`: {e}", label.text));
                        if !self.turned_name(name, t, scope, said.clone()) {
                            self.diagnostic(said);
                        }
                    }
                },
                InstVal::Ref(r) => {
                    let text = ref_text(r);
                    if let Ok(v) = super::values::value_aff(&text, vals, self.units) {
                        numbers.insert(name, v);
                        continue;
                    }
                    // geometry, or a group whose numbers it carries, as a definition's member
                    super::copy_members(vals, &text, &name, &mut numbers);
                    let (r, read) = match self.file_group(&text, scope) {
                        Some(abs) => anywhere(&abs, r.span),
                        None => (r.clone(), scope.clone()),
                    };
                    self.checks.group_fields.push((name.clone(), field.span));
                    self.aliases.push((name, r, read));
                }
                InstVal::Hint(..) => self.err(Code::E103, field.span,
                    "a `hint(…)` leaves a call's formal unbound and seeds it; a group's member \
                     is a value"),
            }
        }
        Vals::of(numbers.into_iter().map(|(k, v)| (format!("{read_as}{}", &k[at.len()..]), v))
            .collect())
    }

    /// Bind an instantiation's arguments to the component's formals.
    ///
    /// An entity argument *aliases*: the formal and the actual denote one entity, at no cost.  A
    /// value argument is worked out here and is a number from then on.
    ///
    /// The alias is recorded under the instance's **absolute** prefix, `{prefix}{inst}.{formal}`,
    /// resolved in the caller's scope.  Absolute, because that is the one key every reader already reaches —
    /// `lookup` walks a statement's prefixes outward, so the formal is found from a `repeat` in
    /// the body (`f.#3.1.hub` misses, `f.hub` hits), from a nested instance's own arguments
    /// (`Inner(q)` resolves `q` in `Outer`'s scope, where `o.q` is an alias), and separately per
    /// copy of an instance inside a block (`#3.0.s.b` and `#3.1.s.b` are two keys).  Keyed by
    /// the instance's bare name, as it once was, all three of those collapsed: a block's prefix
    /// was read back as the instance name, an outer formal was not yet bound when the inner
    /// alias looked for it, and three copies of `s` wrote one key, so every copy was bound to
    /// the last actual and the drawing came out silently wrong (issue #43).
    fn bind(
        &mut self,
        comp: &Component,
        inst: &crate::syntax::Instance,
        scope: &Scope,
        vals: &Vals,
    ) -> (BTreeMap<String, Aff>, BTreeMap<String, String>) {
        use crate::syntax::{InstVal, Ty};
        let prefix = scope.prefix().to_string();
        let mut sub: BTreeMap<String, Aff> = BTreeMap::new();
        let mut sides: BTreeMap<String, String> = BTreeMap::new();
        for (formal, a) in formals_of(comp, inst) {
            let Some(f) = formal else {
                self.err(
                    Code::E103,
                    a.span,
                    format!("`{}` has no such parameter", inst.component.text),
                );
                continue;
            };
            // a group written where it is taken (#594) is one of the call's own, defined under a
            // key no source writes and handed on by it, as a group named first would be, with
            // its numbers read from there
            let literal = match (&f.ty, &a.value) {
                (Ty::Group, InstVal::Group(fields)) => {
                    let at = keys::literal(&formal_name(&prefix, &inst.name.text, &f.name.text));
                    let numbers = self.group_literal(&at, &f.name.text, fields, scope, vals);
                    Some((numbers, InstVal::Ref(Ref::dotted(&at, a.span))))
                }
                _ => None,
            };
            match (&f.ty, literal.as_ref().map_or(&a.value, |(_, named)| named)) {
                // braces are a definition's, or a member's of one, or a group formal's argument
                (ty, InstVal::Group(_)) => {
                    self.err(Code::E103, a.span, format!(
                        "`{}` takes no group: a group is written in braces where it is defined, \
                         `g := {{…}}`, or where a `group` formal is given one", f.name.text));
                    if ty.number() {
                        self.refuse(formal_name(&prefix, &inst.name.text, &f.name.text));
                    }
                }
                // a group and a set are bound alike, an alias carrying the actual's numbers
                // (`s.r` of a sphere); which the formal wants is checked once names are known
                (ty @ (Ty::Group | Ty::Set), InstVal::Ref(r)) => {
                    // what a body reads of its file, it hands on (#594): a file's group named
                    // inside a definition is the file's, under the key the walk holds it by — as
                    // a group written here is, whose numbers are read by the formal's name
                    let text = ref_text(r);
                    // a number of a block, whatever the document calls so around it (#1865)
                    if literal.is_none() && !scope.closed && vals.has_inside(&text) {
                        self.err(Code::E103, a.span, format!(
                            "`{}` wants a group or layout instance, not `{text}`, a number",
                            f.name.text));
                        self.checks.voided.insert(
                            formal_name(&prefix, &inst.name.text, &f.name.text));
                        continue;
                    }
                    let (file, actual) = match &literal {
                        Some(_) => (Some(text), f.name.text.clone()),
                        None => match self.file_group_any(&text, scope) {
                            Some(k) if self.carries_geometry(&k, 0) => {
                                self.err(Code::E103, a.span, format!(
                                    "`{text}` names geometry of the file, which a definition \
                                     reads only as it is handed it: take it as a formal"));
                                self.checks.voided.insert(
                                    formal_name(&prefix, &inst.name.text, &f.name.text));
                                continue;
                            }
                            k => (k, text),
                        },
                    };
                    let (r, scope) = match file {
                        Some(abs) => anywhere(&abs, r.span),
                        None => (r.clone(), scope.clone()),
                    };
                    let (r, scope) = (&r, &scope);
                    let vals = literal.as_ref().map_or(vals, |(numbers, _)| numbers);
                    let key = formal_name(&prefix, &inst.name.text, &f.name.text);
                    // typed by an interface (§8.1 [0.84]): a group of its own holding what the
                    // interface declares, the whole argument under a key no source writes, for
                    // what it asks of it to be judged once every name is known
                    // — unless it is known to be none, which is said of the argument alone (#317)
                    let void = self.checks.void.contains(&key);
                    if let Some(shape) = self.formal_shape(comp, f).filter(|_| !void) {
                        self.interface_numbers(&shape, &actual, &f.name.text, vals, &mut sub, a.span);
                        self.bind_typed(shape, &key, r, scope, a.span, *ty, actual);
                        continue;
                    }
                    self.aliases.push((key.clone(), r.clone(), scope.clone()));
                    self.checks.groups.push((key, a.span, *ty));
                    super::copy_members(vals, &actual, &f.name.text, &mut sub);
                }
                // a point formal drawn in a plane, only seeded: the instance's own point,
                // made where the instance is walked (`owned_points`)
                (Ty::Ent(_), InstVal::Hint(..)) if f.within.is_some() => {}
                (Ty::Quantity(q), InstVal::Hint(..)) => {
                    self.err(Code::E040, a.span, super::values::never_unknown(&f.name.text, *q));
                    self.refuse(formal_name(&prefix, &inst.name.text, &f.name.text));
                }
                (ty @ (Ty::Group | Ty::Set | Ty::Ent(_) | Ty::Path), InstVal::Hint(..)) => {
                    self.err(Code::E103, a.span,
                        format!("`{}` is not a number, so there is nothing to seed", f.name.text));
                    let key = formal_name(&prefix, &inst.name.text, &f.name.text);
                    match ty {
                        Ty::Group | Ty::Set => {
                            self.checks.voided.insert(key);
                        }
                        _ => self.refuse(key),
                    }
                }
                // `beta: hint(15deg)` — the formal stays unbound, an unknown of the drawing like
                // any unbound numeric formal (below), and its solve begins at the number
                (ty @ (Ty::Int | Ty::Scalar | Ty::Length | Ty::Angle), InstVal::Hint(t, _)) => {
                    let name = formal_name(&prefix, &inst.name.text, &f.name.text);
                    match self.seed_number(t, *ty, vals) {
                        Ok(v) if *ty != Ty::Int => {
                            let declared = crate::model::Declared { dim: ty.dim(), seed: Some(v) };
                            self.unknowns.insert(name, declared);
                        }
                        Ok(_) => {
                            self.err(Code::E103, a.span,
                                format!("`{}` is a count, which is never an unknown", f.name.text));
                            self.refuse(name);
                        }
                        Err(e) => self.err(Code::E103, a.span, format!("`{t}`: {e}")),
                    }
                }
                (ty @ (Ty::Group | Ty::Set), InstVal::Expr(t)) => {
                    let what = if *ty == Ty::Set { "a set" } else { "a group or layout instance" };
                    self.err(Code::E103, a.span, format!("`{}` wants {what}, not `{t}`", f.name.text));
                    self.checks.voided.insert(formal_name(&prefix, &inst.name.text, &f.name.text));
                }
                (Ty::Ent(_) | Ty::Path, InstVal::Ref(r)) => {
                    // recorded unresolved; the resolve pass turns it into an absolute name in the
                    // *caller's* scope, which is what makes it an alias rather than a copy
                    let key = formal_name(&prefix, &inst.name.text, &f.name.text);
                    // and what a path is given is judged once its kind is known (#251)
                    if f.ty == Ty::Path {
                        self.checks.paths.push((key.clone(), a.span, f.name.text.clone()));
                    }
                    // (which a curve may be given to, `bounded`)
                    if f.ty == Ty::Ent(crate::model::EntKind::Face) {
                        self.faced.insert(key.clone());
                        self.faced_names.insert(f.name.text.clone());
                    }
                    self.words.arguments.insert(key.clone());
                    self.aliases.push((key, r.clone(), scope.clone()));
                }
                (Ty::Ent(_) | Ty::Path, InstVal::Expr(t)) => {
                    self.err(Code::E103, a.span, no_entity(&f.name.text, t));
                    self.refuse(formal_name(&prefix, &inst.name.text, &f.name.text));
                }
                // **a side is a word** (§9.2): `left`, `right`, or the name of a side the caller
                // was given itself, which is how one is passed down a chain of components
                (Ty::Side, v) => {
                    let w = match v {
                        InstVal::Ref(r) if r.path.is_empty() => r.root.text.clone(),
                        InstVal::Ref(r) => r.root.text.clone(),
                        InstVal::Expr(t) | InstVal::Hint(t, _) => t.clone(),
                        InstVal::Group(_) => unreachable!("refused by the first arm"),
                    };
                    let w = scope.sides.get(&w).cloned().unwrap_or(w);
                    if w == "left" || w == "right" {
                        sides.insert(f.name.text.clone(), w);
                    } else {
                        let m =
                            format!("`{}` is a side: `left` or `right`, not `{w}`", f.name.text);
                        self.err(Code::E103, a.span, m);
                    }
                }
                // A formal *declares* what its argument is — `phi: Angle`, `m: Length` — so the
                // number it stands for carries that dimension through the component's body.
                // This is where `x := w + phi` is caught: nothing else in a component says
                // what a number is, and the substitution `settle` performs erases it.
                (ty, InstVal::Expr(t)) => {
                    self.bind_value(&mut sub, f, *ty, t, vals, scope, &inst.name.text, a.span)
                }
                (ty, InstVal::Ref(r)) => {
                    let t = self.prog.stands(a.span, ref_text(r));
                    self.bind_value(&mut sub, f, *ty, &t, vals, scope, &inst.name.text, a.span)
                }
            }
        }
        // A numeric formal the instance leaves unbound is an **unknown of the drawing**, as an
        // input with no value is at the top of a document — a leg drawn with its crank angle
        // unbound has a crank that turns.  Named under the instance's own prefix (`leg.theta`), so
        // two instances that leave the same formal unbound have two unknowns and not one shared one
        // — and inside a traced component the name is no column of the curve, which is how a nested
        // instance's unbound formal is reported rather than captured by an outer one's.
        for f in &comp.formals {
            // only a number may be left out, an unknown of the drawing (below), or a point drawn
            // in a plane, the instance's own (`owned_points`): an entity, a group or a set left
            // out is said at the call, and not where the body reads it — or nowhere, for a set
            // family's instance nothing uses (§6.21)
            let what = match f.ty {
                Ty::Set => Some("set"),
                Ty::Group => Some("group"),
                Ty::Path => Some("path"),
                // a `frame` formal left out is the instance's own, at rest (`owned_points`)
                Ty::Ent(_) if f.frame => None,
                Ty::Ent(k) if f.within.is_none() => Some(k.as_str()),
                _ => None,
            };
            if let Some(what) = what.filter(|_| arg_of(comp, inst, f).is_none()) {
                self.err(Code::E103, inst.span, format!("missing {what} argument `{}`", f.name.text));
                if matches!(f.ty, Ty::Ent(_) | Ty::Path) {
                    self.refuse(formal_name(&prefix, &inst.name.text, &f.name.text));
                }
                if matches!(f.ty, Ty::Group | Ty::Set) {
                    self.checks.voided.insert(formal_name(&prefix, &inst.name.text, &f.name.text));
                }
            }
            // a side left unbound is not an unknown of the drawing: the *statement* it reaches
            // says nothing about which side, which is the magnitude form and a solution set of
            // both — so it is left out of the table and the body writes no side at all
            if !f.ty.number() || sub.contains_key(&f.name.text) {
                continue;
            }
            let name = formal_name(&prefix, &inst.name.text, &f.name.text);
            // nor is one given what is no number, which was said there (#1854)
            if self.checks.refused_formals.contains(&name) {
                continue;
            }
            // a number with a default (#383): what the call left out is that, and no unknown
            if let Some((text, span)) = &f.default {
                self.bind_value(&mut sub, f, f.ty, text, &Vals::default(), scope, &inst.name.text,
                    *span);
                continue;
            }
            // a quantity is given and never solved for ([0.244]); one seeded was refused above
            if let Ty::Quantity(q) = f.ty {
                if arg_of(comp, inst, f).is_none() {
                    self.err(Code::E040, inst.span, super::values::never_unknown(&f.name.text, q));
                    self.refuse(name);
                    continue;
                }
            }
            // given a text over what runs — a face family's number, worked out at each station, or
            // in the symbolic mode a curve's variables — and kept (`keep_text`): bound, and no
            // unknown
            if self.keeps(&name) {
                continue;
            }
            // one table of every unknown, seeded by the call's `hint(…)` where it wrote one
            let unknown = crate::model::Declared { dim: f.ty.dim(), seed: None };
            self.unknowns.entry(name.clone()).or_insert(unknown);
            // a leg of a family over a chain reads its formal `k` past its own number (#243 L4)
            let mut value = free(name.clone(), f.ty);
            if let Some(&(k, _)) = self.held.legs.get(&name) {
                value.c = k;
            }
            sub.insert(f.name.text.clone(), value);
        }
        (sub, sides)
    }

    /// A module's top-level `param`s, worked out once — in the module's own scope, by their own
    /// names, which has no numbers but its own and those of the modules it `use`s.  Its groups
    /// are known under the module's path (`components.dims.vtwin_dims`), the name a file passes.
    ///
    /// The modules it reads are worked out before it, over a list and not the stack: a chain of
    /// `use`s is as long as what is linked (`modules::MAX_LINKED`), and a stack is not (#1987).
    pub(super) fn module_params(&mut self, k: usize) -> BTreeMap<String, Aff> {
        // each module begun, and those it reads that are still to be asked for, the next last
        let mut open: Vec<(usize, Vec<usize>)> = Vec::new();
        let mut next = Some(k);
        loop {
            if let Some(k) = next.take().filter(|&k| matches!(self.module_vals.get(k), Some(None))) {
                // marked done before the walk, so a module reached again through its own `use`s
                // reads nothing from itself rather than going round
                self.module_vals[k] = Some(BTreeMap::new());
                let mut reads = self.modules_read(k);
                reads.reverse();
                open.push((k, reads));
            }
            let Some((k, reads)) = open.last_mut() else { break };
            next = reads.pop();
            if next.is_none() {
                let k = *k;
                open.pop();
                self.module_vals[k] = Some(self.work_out_params(k));
            }
        }
        self.module_vals.get(k).cloned().flatten().unwrap_or_default()
    }

    /// The modules `work_out_params` reads the numbers of, in the order it asks for them: those
    /// module `k`'s own top level reads by their paths, those it imports names from, and the
    /// files of the numbers a function called in it reads (`called_numbers`), each after its own.
    fn modules_read(&self, k: usize) -> Vec<usize> {
        let prog = self.prog;
        let of = |k: usize| {
            let m = &prog.modules[k];
            let own: BTreeSet<&str> = super::names_made(&m.root.body).map(|(n, _)| n).collect();
            let by_path = m.uses.iter().filter(move |u| !own.contains(super::values::head(&u.name)));
            by_path.chain(m.uses.iter().filter(|u| !u.names.is_empty()))
                .filter_map(|u| prog.module_named(&u.name)).collect::<Vec<usize>>()
        };
        let called: BTreeSet<usize> = prog.written.aliases(Some(k))
            .filter_map(|(_, file, _)| file).filter(|&f| f != k).collect();
        let mut out = of(k);
        for f in called {
            out.extend(of(f));
            out.push(f);
        }
        out
    }

    /// `module_params` of module `k`, those it reads worked out.
    fn work_out_params(&mut self, k: usize) -> BTreeMap<String, Aff> {
        let m = &self.prog.modules[k];
        let scope = Scope { prefixes: vec![format!("{}.", m.name)], module: Some(k), ..Scope::default() };
        let mut vals = Vals::default();
        let (body, uses) = (m.root.body.clone(), m.uses.iter().map(|u| u.name.clone()).collect::<Vec<_>>());
        // the modules it uses first, under their paths, so its own params may read them
        let mut used = self.used_params(&uses, &body);
        used.extend(self.imported_params(Some(k)));
        for (name, v) in &used {
            vals.insert(name.clone(), v.clone());
        }
        self.unworked_in(Some(k)).into_iter().for_each(|n| vals.fail(n));
        for (name, v) in self.called_numbers(Some(k), |_| None) {
            vals.insert(name.clone(), v.clone());
            used.insert(name, v);
        }
        self.params(&body, &mut vals, &scope);
        // and only its own go out: a file reaches another module's numbers through a `use` of
        // its own, so passing these on would only lengthen their names at every level
        let mut vals = vals.into_own();
        vals.retain(|name, _| !used.contains_key(name));
        vals
    }

    /// **The constants a definition reads** (#461 PC1, PC2): the numbers of the file it is written
    /// in that are worked out while elaborating and read no unknown — its own top-level values
    /// and groups, and those of the modules it `use`s, by the names the file reads them by
    /// (`engine.dims.L`, or `L` where `use engine.dims (L)` lists it).  A definition is a
    /// function of its formals, and a constant is part of what it *is*, as a number written in
    /// its body is; a value that is or reads an unknown (`param c: Length`) is no constant and
    /// stays out of reach (`out_of_reach`).  The document's are its root's, less the numbers of
    /// its root's instances (`ball.r`) and what its `preview` states, which a document using it
    /// would not have: so a definition means the same opened and used.  Read under every
    /// instance's call numbers and every word's parameters, which hide them.
    /// Beside them, the names of the file's numbers that are no constants.
    pub(super) fn file_numbers(&mut self, module: Option<usize>) -> super::FileNumbers {
        if let Some(t) = self.constants.get(&module) {
            return t.clone();
        }
        let table: BTreeMap<String, Aff> = match module {
            Some(k) => self.module_numbers(k),
            None => {
                let prog = self.prog;
                let mut not: BTreeSet<String> = BTreeSet::new();
                for st in &prog.root().body {
                    let shown = super::words::previewed(prog, st);
                    match &st.kind {
                        StmtKind::Instance(i) => not.insert(i.name.text.clone()),
                        StmtKind::Param(p) if shown => not.insert(p.name.text.clone()),
                        StmtKind::Group(g) if shown => not.insert(g.name.text.clone()),
                        _ => false,
                    };
                }
                let mut t = self.file_vals.under("");
                t.retain(|k, _| !super::words::among(&not, k));
                t
            }
        };
        let mut table = table;
        let called = self.called_numbers(module, |x| table.get(x).cloned());
        table.extend(called);
        let (table, unknown): (BTreeMap<String, Aff>, BTreeMap<String, Aff>) =
            table.into_iter().partition(|(_, v)| v.free.is_none());
        let mut table = Vals::of(table);
        self.unworked_in(module).into_iter().for_each(|n| table.fail(n));
        let t = (std::rc::Rc::new(table),
                 std::rc::Rc::new(unknown.into_keys().collect::<BTreeSet<String>>()));
        self.constants.insert(module, t.clone());
        t
    }

    /// **The definitions `file` names that did not work out**, by the names it reads them by: its
    /// own, those of the modules it `use`s and those it imports bare, each said where it is
    /// written, so what reads one through a file's constants is as quiet as what reads it beside
    /// them (#1855).
    pub(super) fn unworked_in(&self, file: Option<usize>) -> Vec<String> {
        let prog = self.prog;
        let of = |m: &str| {
            let under = format!("{m}.");
            self.checks.unworked.range(under.clone()..).take_while(|n| n.starts_with(&under))
                .cloned().collect::<Vec<String>>()
        };
        let mut out: Vec<String> = match file {
            Some(k) => of(&prog.modules[k].name).iter()
                .map(|n| n[prog.modules[k].name.len() + 1..].to_string()).collect(),
            None => {
                let calls: BTreeSet<&str> = prog.root().body.iter().filter_map(|st| match &st.kind {
                    StmtKind::Instance(i) => Some(i.name.text.as_str()),
                    _ => None,
                }).collect();
                self.file_vals.failures().filter(|n| !calls.contains(super::values::head(n)))
                    .cloned().collect()
            }
        };
        for u in prog.use_stmts(file) {
            let whole = of(&u.name);
            out.extend(u.names.iter().map(|n| &n.text)
                .filter(|n| whole.contains(&format!("{}.{n}", u.name))).cloned());
            out.extend(whole);
        }
        out
    }

    /// Every number module `k`'s file names: its own, those of the modules it `use`s, and those it
    /// imports bare.
    fn module_numbers(&mut self, k: usize) -> BTreeMap<String, Aff> {
        let uses: Vec<String> =
            self.prog.modules[k].uses.iter().map(|u| u.name.clone()).collect();
        let prog = self.prog;
        let mut t = self.used_params(&uses, &prog.modules[k].root.body);
        t.extend(self.imported_params(Some(k)));
        t.extend(self.module_params(k));
        t
    }

    /// **The numbers functions called in `file` read** (#825) by a name of another file, or by
    /// one of `file` something nearer hides (`numbers::Written`): each under the name it was
    /// written by, `file`'s own as `own` gives them.
    pub(super) fn called_numbers(&mut self, file: Option<usize>, own: impl Fn(&str) -> Option<Aff>)
        -> BTreeMap<String, Aff> {
        let prog = self.prog;
        let mut files: BTreeMap<usize, BTreeMap<String, Aff>> = BTreeMap::new();
        let mut out = BTreeMap::new();
        for (name, of, number) in prog.written.aliases(file) {
            let v = match of {
                of if of == file => own(number),
                Some(k) => files.entry(k).or_insert_with(|| self.module_numbers(k))
                    .get(number).cloned(),
                None => None,
            };
            if let Some(v) = v {
                out.insert(name.to_string(), v);
            }
        }
        out
    }

    /// **The values and groups a file imports bare** (§14.4 [0.48]): `use components.dims
    /// (vtwin_dims)` reads `vtwin_dims` and its members as the module's, beside their full path.
    /// A group so imported is an alias of the module's, so a call is handed it by either name.
    pub(super) fn imported_params(&mut self, from: Option<usize>) -> BTreeMap<String, Aff> {
        let mut out: BTreeMap<String, Aff> = BTreeMap::new();
        let prog = self.prog;
        for u in prog.use_stmts(from).iter().filter(|u| !u.names.is_empty()) {
            let module = &u.name;
            let Some(k) = prog.module_named(module) else { continue };
            let params = self.module_params(k);
            for n in u.names.iter().map(|n| &n.text) {
                let member = format!("{n}.");
                for (key, v) in &params {
                    if key == n || key.starts_with(&member) {
                        out.insert(key.clone(), v.clone());
                    }
                }
                let full = format!("{module}.{n}");
                if from.is_none() && self.group_known(&full) {
                    let root = Scope { prefixes: vec![String::new()], ..Scope::default() };
                    self.aliases.push((n.clone(), Ref::new(full), root));
                }
            }
        }
        out
    }

    /// The params of the modules a file names in its `use`s, each under the module's full path
    /// (`hardware.nut14_af`, `components.dims.vtwin_dims.bore`): nothing a module defines is read
    /// bare outside it (§14.4).  `body` is the file's own top level, whose names hide a module's
    /// path beginning with one (#1865): `dims.w` is the file's `dims`, though it `use`s a `dims`.
    pub(super) fn used_params(&mut self, uses: &[String], body: &[Stmt]) -> BTreeMap<String, Aff> {
        let own: BTreeSet<&str> = super::names_made(body).map(|(n, _)| n).collect();
        let mut out: BTreeMap<String, Aff> = BTreeMap::new();
        for name in uses {
            if own.contains(super::values::head(name)) {
                continue;
            }
            let Some(k) = self.prog.modules.iter().position(|m| &m.name == name) else { continue };
            for (n, v) in self.module_params(k) {
                out.insert(format!("{name}.{n}"), v);
            }
        }
        out
    }

    /// **An instance's numbers are read by its name** (`ball.r`): each numeric formal of every
    /// instance a body writes goes into the body's `vals` as `{instance}.{formal}` — the number
    /// it was given, or its default, or the drawing's unknown it became where it was left unbound
    /// or seeded (`bind`'s name) — so a dimension reads it as it reads a group's member, and an
    /// instance handed on as a group carries it (`bind`'s group arm copies `{actual}.…`).  Read
    /// before the body's statements are walked, as its `param`s are (P2: a dimension above the
    /// call reads it too); one a definition reads is worked out among them (`members`), and kept.
    pub(super) fn instance_numbers(
        &mut self,
        body: &[Stmt],
        vals: &mut Vals,
        scope: &Scope,
    ) {
        for st in body {
            let StmtKind::Instance(inst) = &st.kind else { continue };
            let Ok(index) = self.prog.resolve_component(&inst.component.text, scope.module) else {
                continue;
            };
            let comp = &self.prog.components[index];
            let (numbers, failed) = self.call_numbers(comp, inst, vals, scope.prefix(), false);
            for (f, _) in failed.iter().filter(|(_, e)| super::values::is_unworked(e)) {
                vals.fail(format!("{}.{f}", inst.name.text));
            }
            // a number given as a text over a curve's variables is that text here too, as `bind`
            // keeps it, and not the unknown a formal nothing binds is
            if self.sym.is_some() {
                self.keep_call(inst, vals, scope);
            }
            for (f, v) in numbers {
                if !self.keeps(&formal_name(scope.prefix(), &inst.name.text, &f)) {
                    vals.or_insert(format!("{}.{f}", inst.name.text), v);
                }
            }
        }
    }

    /// Each number the call `inst` gives as a text that comes to no value, kept under its formal's
    /// name inside the instance (`keep_text`), before the body's statements are walked: a relation
    /// or a definition above the call reads it too (P2).
    pub(super) fn keep_call(&mut self, inst: &crate::syntax::Instance, vals: &Vals,
                            scope: &Scope) {
        use crate::syntax::InstVal;
        let Ok(k) = self.prog.resolve_component(&inst.component.text, scope.module) else { return };
        let comp = &self.prog.components[k];
        for (f, a) in formals_of(comp, inst) {
            let Some(f) = f.filter(|f| f.ty.number()) else { continue };
            let text = match &a.value {
                InstVal::Expr(t) => t.clone(),
                InstVal::Ref(r) => ref_text(r),
                InstVal::Hint(..) | InstVal::Group(_) => continue,
            };
            if super::values::value_minted(&text, vals, self.units, "").is_err() {
                let abs = formal_name(scope.prefix(), &inst.name.text, &f.name.text);
                self.keep_text(abs, &text, a.span, vals, scope);
            }
        }
    }

    /// **The numbers a call gives its formals** (`bind`'s, by its rules — `formals_of`, `typed`,
    /// a default where the call leaves one out — saying nothing, as `bind` says it where the call
    /// is walked): each numeric formal what it is given, else its default, else the drawing's
    /// unknown it becomes (`{prefix}{instance}.{formal}`); and, with `groups`, the numbers a group
    /// or a set formal carries under its name (`s.pcb_t`), only what its interface declares where
    /// one types it.  Beside them, why each number the call gives does not work out, which `bind`
    /// says at the call, by the formal: a body read from outside (`members`) is refused where one
    /// did not work out, and one `bind` was found to refuse (`Checks::unread`), or given a number
    /// that did not work out itself, is no unknown but failed (`Table::failed`).
    pub(super) fn call_numbers(
        &self,
        comp: &Component,
        inst: &crate::syntax::Instance,
        vals: &Vals,
        prefix: &str,
        groups: bool,
    ) -> (BTreeMap<String, Aff>, Vec<(String, String)>) {
        use crate::syntax::InstVal;
        let mut sub: BTreeMap<String, Aff> = BTreeMap::new();
        let mut failed = Vec::new();
        for f in comp.formals.iter().filter(|f| f.ty.number()) {
            let name = &f.name.text;
            if self.checks.unread.contains(&formal_name(prefix, &inst.name.text, name)) {
                failed.push((name.clone(), super::values::unworked(name)));
            }
        }
        for (f, a) in formals_of(comp, inst) {
            let Some(f) = f else { continue };
            if failed.iter().any(|(n, _)| *n == f.name.text) {
                continue;
            }
            let text = match (&f.ty, &a.value) {
                (Ty::Group | Ty::Set, value) if groups => {
                    // a group written where it is taken is read by the formal's name, as `bind`
                    // reads `group_literal`'s numbers
                    let (actual, literal) = match value {
                        InstVal::Ref(r) => (ref_text(r), None),
                        InstVal::Group(fields) => {
                            let mut members = Vec::new();
                            super::values::members_of(&f.name.text, fields, &mut members);
                            let mut numbers: BTreeMap<String, Aff> = BTreeMap::new();
                            for (name, _, field) in members {
                                let (t, named) = match &field.value {
                                    InstVal::Expr(t) => (t.clone(), false),
                                    InstVal::Ref(r) => (ref_text(r), true),
                                    _ => continue,
                                };
                                let at = formal_name(prefix, &inst.name.text, &name);
                                match super::values::value_minted(&t, vals, self.units, &at) {
                                    Ok(v) => {
                                        numbers.insert(name, v);
                                    }
                                    // a group the member names, whose numbers it carries
                                    Err(_) if named => {
                                        super::copy_members(vals, &t, &name, &mut numbers)
                                    }
                                    Err(_) => {}
                                }
                            }
                            (f.name.text.clone(), Some(Vals::of(numbers)))
                        }
                        _ => continue,
                    };
                    let from = literal.as_ref().unwrap_or(vals);
                    match self.formal_shape(comp, f) {
                        Some(shape) => {
                            super::interfaces::shaped_numbers(&shape, &actual, &f.name.text, from,
                                &mut sub);
                        }
                        None => super::copy_members(from, &actual, &f.name.text, &mut sub),
                    }
                    continue;
                }
                (ty, _) if !ty.number() => continue,
                (_, InstVal::Expr(t)) => t.clone(),
                (_, InstVal::Ref(r)) => self.prog.stands(a.span, ref_text(r)),
                (_, InstVal::Hint(..) | InstVal::Group(_)) => continue,
            };
            let own = formal_name(prefix, &inst.name.text, &f.name.text);
            match super::values::value_minted(&text, vals, self.units, &own)
                .and_then(|v| typed(v, f.ty, &f.name.text)) {
                Ok(v) => {
                    sub.insert(f.name.text.clone(), v);
                }
                Err(e) => failed.push((f.name.text.clone(), format!("`{}`: {e}", f.name.text))),
            }
        }
        for f in comp.formals.iter().filter(|f| f.ty.number()) {
            let unworked = |(n, e): &(String, String)| *n == f.name.text
                && super::values::is_unworked(e);
            if sub.contains_key(&f.name.text) || failed.iter().any(unworked) {
                continue;
            }
            let default = f.default.as_ref().and_then(|(text, _)| {
                let own = formal_name(prefix, &inst.name.text, &f.name.text);
                super::values::value_minted(text, &Vals::default(), self.units, &own)
                    .and_then(|v| typed(v, f.ty, &f.name.text)).ok()
            });
            let v = default.unwrap_or_else(|| {
                free(formal_name(prefix, &inst.name.text, &f.name.text), f.ty)
            });
            sub.insert(f.name.text.clone(), v);
        }
        (sub, failed)
    }

    /// One value argument, worked out and bound under the formal's *declared* dimension.
    ///
    /// The formal declares, so it wins — but an argument that said what it was and disagreed is
    /// reported: `Tooth(a0: 30mm)` is a mistake, not a conversion.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn bind_value(
        &mut self,
        sub: &mut BTreeMap<String, Aff>,
        f: &crate::syntax::Formal,
        ty: Ty,
        text: &str,
        vals: &Vals,
        scope: &Scope,
        inst: &str,
        span: Span,
    ) {
        let abs = formal_name(scope.prefix(), inst, &f.name.text);
        match super::values::value_minted(text, vals, self.units, &abs) {
            Ok(a) => match typed(a, ty, &f.name.text) {
                Ok(v) => {
                    self.limited(&v);
                    sub.insert(f.name.text.clone(), v);
                }
                Err(e) => {
                    self.err(Code::E103, span, e);
                    self.refuse(abs);
                }
            },
            // one reading what did not work out is said where that is, and refused here (#824)
            Err(e) if self.sym.is_none() && super::values::is_unworked(&e) => {
                self.refuse(abs);
            }
            // a text a curve's variables leave no value to — kept, in the symbolic mode,
            // under the name the formal has inside the instance; a mistake, on the sheet
            Err(e) => {
                if !self.keep_text(abs.clone(), text, span, vals, scope) {
                    self.err(Code::E103, span, format!("`{}`: {e}", f.name.text));
                    let free = |n: &String| vals.get(n).map_or_else(
                        || self.unknowns.contains_key(n), |v| v.free.is_some());
                    let read = expr::parse_in(text, self.units).map(|p| p.body.deps());
                    if read.is_ok_and(|r| r.iter().any(free)) {
                        self.checks.over_unknown.insert(abs.clone());
                    }
                    self.refuse(abs);
                }
            }
        }
    }
}

/// Why `what`, a number, is not what the formal `f` takes, which is something drawn.
pub(super) fn no_entity(f: &str, what: &str) -> String {
    format!("`{f}` wants an entity, and `{what}` is a number")
}

/// The argument a call gives formal `f`: by its label, or by its place before every label.
fn arg_of<'i>(comp: &Component, inst: &'i crate::syntax::Instance, f: &crate::syntax::Formal)
    -> Option<&'i crate::syntax::InstArg> {
    arg_index(comp, inst, f).map(|i| &inst.args[i])
}

/// Where in the call `arg_of`'s argument is written.
pub(super) fn arg_index(comp: &Component, inst: &crate::syntax::Instance, f: &crate::syntax::Formal)
    -> Option<usize> {
    inst.args.iter().enumerate().position(|(i, a)| a.label.as_ref().map_or_else(
        || comp.formals.get(i).is_some_and(|p| p.name.text == f.name.text),
        |l| l.text == f.name.text))
}

impl Walk<'_> {
    /// **The points an instance owns** (§5 [0.95]): each `point in P` formal its call leaves out
    /// or only seeds, declared as its body would declare it — `center := point in on`, under the
    /// formal's name, seeded by `center: hint((x, y))` in the plane's coordinates — and made by
    /// the call's own statement, so the call is what deletes and describes it.
    pub(super) fn owned_points(&mut self, comp: &Component, inst: &crate::syntax::Instance,
        st: &Stmt, vals: &Vals) -> Vec<Stmt> {
        use crate::syntax::{Chained, DeclName, InstVal, Membership};
        let mut out = Vec::new();
        for f in &comp.formals {
            // a `frame` formal left out (#383): the instance's own frame, declared bare — at
            // rest, and as an observer the world
            if f.frame && arg_of(comp, inst, f).is_none() {
                let at = Span::at(st.span.lo as usize);
                let name = Name { text: f.name.text.clone(), span: at };
                let d = Decl::frame(DeclName::Written(name));
                out.push(Stmt { id: st.id, kind: StmtKind::Decl(d), span: st.span,
                    chained: Chained::No });
                continue;
            }
            // one drawn in no plane formal is refused at the call (`check_call`), and not made
            let plane_ty = Ty::Ent(crate::model::EntKind::Frame);
            let Some(plane) = f.within.as_ref()
                .filter(|w| comp.formals.iter().any(|g| g.name.text == w.text && g.ty == plane_ty))
            else {
                continue;
            };
            let seed = match arg_of(comp, inst, f) {
                None => [0.0; 2],
                Some(a) => match &a.value {
                    InstVal::Hint(text, _) => match self.seed_point(text, vals) {
                        Ok(seed) => seed,
                        Err(m) => {
                            self.err(Code::E103, a.span, format!("`{}`: {m}", f.name.text));
                            [0.0; 2]
                        }
                    },
                    // given: the formal aliases what it was given (`bind`)
                    _ => continue,
                },
            };
            // said, where anything is, at the call
            let at = Span::at(st.span.lo as usize);
            let name = Name { text: f.name.text.clone(), span: at };
            let mut d = Decl::point(DeclName::Written(name), seed, None);
            let root = Name { text: plane.text.clone(), span: at };
            let on = Ref { root, path: Vec::new(), span: at };
            d.membership = Membership::written_at(on, Span::default());
            let kind = StmtKind::Decl(d);
            out.push(Stmt { id: st.id, kind, span: st.span, chained: Chained::No });
        }
        out
    }

    /// A point's seed as a call writes it, `(x, y)`: two lengths in the plane it is drawn in.
    fn seed_point(&self, text: &str, vals: &Vals) -> Result<[f64; 2], String> {
        let said = "a point's seed is its place in its plane, `hint((x, y))`";
        let inner = text.trim().strip_prefix('(').and_then(|t| t.strip_suffix(')')).ok_or(said)?;
        // split at the commas outside any bracket an expression opens: two coordinates
        let (mut parts, mut depth, mut from) = (Vec::new(), 0i32, 0);
        for (i, c) in inner.char_indices() {
            match c {
                '(' | '[' => depth += 1,
                ')' | ']' => depth -= 1,
                ',' if depth == 0 => {
                    parts.push(&inner[from..i]);
                    from = i + 1;
                }
                _ => {}
            }
        }
        parts.push(&inner[from..]);
        let [x, y] = parts.as_slice() else { return Err(said.to_string()) };
        Ok([self.seed_number(x, Ty::Length, vals)?, self.seed_number(y, Ty::Length, vals)?])
    }
}

/// The formal each argument of a call lands on, in order: by its label, else by its place among
/// the unlabelled arguments — `None` where the component has no such formal.  `bind` and
/// `instance_numbers` read a call through this one rule, so `ball.r` read early is the number the
/// body is given.
pub(super) fn formals_of<'c, 'i>(
    comp: &'c Component,
    inst: &'i crate::syntax::Instance,
) -> Vec<(Option<&'c crate::syntax::Formal>, &'i crate::syntax::InstArg)> {
    let mut positional = 0usize;
    inst.args
        .iter()
        .map(|a| {
            let f = match &a.label {
                Some(l) => comp.formals.iter().find(|f| f.name.text == l.text),
                None => {
                    positional += 1;
                    comp.formals.get(positional - 1)
                }
            };
            (f, a)
        })
        .collect()
}

/// The absolute name of a formal of the instance `inst` written under `prefix` (`leg.theta`): the
/// key its alias is filed under, the unknown a numeric one is where the call leaves it unbound,
/// and where a trace keeps an argument's text.
fn formal_name(prefix: &str, inst: &str, formal: &str) -> String {
    format!("{prefix}{inst}.{formal}")
}

/// A file's group named by the key the walk holds it under (`file_group`), and the scope that
/// reads such a key from anywhere.
fn anywhere(abs: &str, span: Span) -> (Ref, Scope) {
    (Ref::dotted(abs, span), Scope::absolute())
}
