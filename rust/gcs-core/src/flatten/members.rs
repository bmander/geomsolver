//! **An instance's numbers read from outside it** (`shield.top`, `uno.jack_y`): a number its
//! body defines, worked out from what its call gives it where the call is written — among the
//! definitions of the body writing the call (`Walk::params`), so a definition there, a dimension
//! or another call reads it as it reads `ball.r`, and its formula is written once, in the
//! component.
//!
//! The body is not walked for it: its numbers are worked out on demand, each over the numbers its
//! call gives its formals (`Walk::call_numbers`), the constants of the file it is written in
//! (`Walk::file_numbers`) and the body's own numbers it reads in turn, a number of an instance
//! it writes among them.  Nothing is said of the body here: its walk says what is wrong with it,
//! where it is written.

use super::*;
use super::values::{is_reference, group_members};
use crate::syntax::{InstVal, Instance};
use std::rc::Rc;

/// The constants of the file a body is written in, and which file that is: the one its calls
/// name their components in.
#[derive(Clone)]
pub(super) struct Constants {
    pub module: Option<usize>,
    pub table: Rc<Vals>,
}

/// One body read from outside: its numbers worked out on demand, over its call's.
struct Read<'c> {
    /// The instance's key (`shield.`), under which an unknown its call leaves is named.
    key: String,
    table: Vals,
    defs: BTreeMap<String, (String, Option<Ty>)>,
    calls: BTreeMap<&'c str, &'c Instance>,
    constants: Constants,
    /// The numbers being worked out, which one reading itself reaches again.
    busy: BTreeSet<String>,
    /// The groups whose numbers are in the table by their names (`Walk::whole`), or being put.
    whole: BTreeSet<String>,
}

/// **The numbers a body defines** that are read from outside it, by name: each `name := …` and
/// `param` with a value — the text after `:=` and the type it declared — and each number of a
/// group it writes (`dims.w`).  A `when`'s are its own, and a parameter axis runs.
pub(super) fn defined(comp: &Component) -> BTreeMap<String, (String, Option<Ty>)> {
    let mut out = BTreeMap::new();
    for st in &comp.body {
        match &st.kind {
            StmtKind::Param(pd) if pd.bound() && pd.over().is_none() => {
                let ty = pd.input.as_ref().and_then(|i| i.ty);
                out.entry(pd.name.text.clone()).or_insert((pd.text.clone(), ty));
            }
            StmtKind::Group(g) => {
                for (name, _, field) in group_members(g) {
                    let text = match &field.value {
                        InstVal::Expr(t) => t.clone(),
                        InstVal::Ref(r) => crate::syntax::ref_text(r),
                        _ => continue,
                    };
                    out.entry(name).or_insert((text, None));
                }
            }
            _ => {}
        }
    }
    out
}

/// Whether a number's text is a name and nothing else, a copy's or an item's index in it allowed
/// (`pins[0]`, `rows[1].top`): what may be geometry or a group as well as a number.
fn may_name(text: &str) -> bool {
    let mut depth = 0;
    let bare: String = text.chars().filter(|&c| {
        depth += (c == '[') as i32;
        let out = depth == 0;
        depth -= (c == ']') as i32;
        out
    }).collect();
    // (or an axis or a line turned round, `-std.x`, #1897)
    let mut bare = bare.trim();
    while let Some(of) = bare.strip_prefix('-') {
        let of = of.trim_start();
        let within = of.strip_prefix('(').and_then(|t| t.trim_end().strip_suffix(')'));
        bare = within.unwrap_or(of).trim();
    }
    is_reference(bare)
}

/// What a path into an instance names, where that is one of its numbers (`Walk::offers`).
pub(super) struct Offer {
    /// Whether the number's text is a name and nothing else (`alias := sizes`, `side: pins[0]`),
    /// which may name a group or geometry rather than a number, or it is read through a name for
    /// a group that may lack it: nothing is said here where it is none.
    pub named: bool,
    /// The path past a group formal of the component it comes to (`b.r` of `part.end.bolts.r`,
    /// where `end := {bolts: b}`): a number the call gives, if it gives one (`given_by`).
    pub past: Option<String>,
}

/// What a call gives the path past a group formal its body reads (`b.r`).
pub(super) enum Given {
    /// A number written there, `Part(b: {r: 2 * w})`.
    Number,
    /// What a name there stands for, as the body writing the call reads it: `bolts.r` of
    /// `Part(b: bolts)`.
    Named(String),
}

/// What the call `inst` of `comp` gives `path`, one past a group formal of it.
pub(super) fn given_by(comp: &Component, inst: &Instance, path: &str) -> Option<Given> {
    fn within(at: &str, value: &InstVal, path: &str) -> Option<Given> {
        let rest = if at == path { None } else { Some(past(path, at)?) };
        match (value, rest) {
            (InstVal::Ref(r), rest) => {
                let to = crate::syntax::ref_text(r);
                Some(Given::Named(rest.map_or(to.clone(), |rest| format!("{to}.{rest}"))))
            }
            (InstVal::Expr(_), None) => Some(Given::Number),
            (InstVal::Group(fields), Some(_)) => fields.iter().find_map(|f| {
                within(&format!("{at}.{}", f.label.as_ref()?.text), &f.value, path)
            }),
            _ => None,
        }
    }
    super::bindings::formals_of(comp, inst).into_iter().find_map(|(f, a)| {
        within(&f.filter(|f| f.ty == Ty::Group)?.name.text, &a.value, path)
    })
}

/// The dotted beginnings of a path, the longest first and the path itself not among them, each
/// with what stands past it: `end.bolts` and `r`, then `end` and `bolts.r`.
pub(super) fn beginnings(path: &str) -> impl Iterator<Item = (&str, &str)> {
    path.rmatch_indices('.').map(|(i, _)| (&path[..i], &path[i + 1..]))
}

/// **A group's member that names a group is that group** (#1984), and so is a name for one:
/// what `path` is read as through the longest beginning of it whose text, of `text_of`, is a name
/// and nothing else — `bolts.r` of `end.bolts.r`, where `end := {bolts: bolts}`.
pub(super) fn through<'t>(path: &str, text_of: impl Fn(&str) -> Option<&'t str>)
    -> Option<String> {
    beginnings(path).find_map(|(at, rest)| Some((text_of(at)?, rest)))
        .filter(|(text, _)| is_reference(text))
        .map(|(text, rest)| format!("{}.{rest}", text.trim()))
}

/// Whether the number `parts` names in an instance of `comp` (`offers`) is one a call gives, a
/// formal of its component or of an instance its body writes, and not one a body defines.
pub(super) fn is_given(prog: &Program, comp: &Component, parts: &[&str], depth: usize) -> bool {
    match parts {
        [] => false,
        [one] => comp.formals.iter().any(|f| f.ty.number() && f.name.text == *one),
        [head, rest @ ..] => depth < MAX_DEPTH && calls(&comp.body).get(head)
            .and_then(|i| prog.resolve_component(&i.component.text, comp.module).ok())
            .is_some_and(|k| is_given(prog, &prog.components[k], rest, depth + 1)),
    }
}

/// The texts a call writes for its arguments, a group's written in place among them.
pub(super) fn texts(args: &[crate::syntax::InstArg], out: &mut Vec<String>) {
    for a in args {
        match &a.value {
            InstVal::Expr(t) | InstVal::Hint(t, _) => out.push(t.clone()),
            InstVal::Ref(r) => out.push(crate::syntax::ref_text(r)),
            InstVal::Group(fields) => texts(fields, out),
        }
    }
}

/// **The names the call `inst` of `comp` hands on as groups**, each with the path `comp`'s body
/// reads it by: the group formal it is given, and the members of a group written in place after it
/// (`G(post: p)` is `post`, `G(post: {foot: p})` is `post.foot`).
pub(super) fn handed<'i>(comp: &Component, inst: &'i Instance) -> Vec<(String, &'i Ref)> {
    fn within<'i>(at: &str, value: &'i InstVal, out: &mut Vec<(String, &'i Ref)>) {
        match value {
            InstVal::Ref(r) => out.push((at.to_string(), r)),
            InstVal::Group(fields) => for f in fields {
                if let Some(l) = &f.label {
                    within(&format!("{at}.{}", l.text), &f.value, out);
                }
            },
            InstVal::Expr(_) | InstVal::Hint(..) => {}
        }
    }
    let mut out = Vec::new();
    for (f, a) in super::bindings::formals_of(comp, inst) {
        if let Some(f) = f.filter(|f| f.ty == Ty::Group) {
            within(&f.name.text, &a.value, &mut out);
        }
    }
    out
}

/// What of `path` stands past `at`: `top` of `post.top` past `post`.
fn past<'p>(path: &'p str, at: &str) -> Option<&'p str> {
    path.strip_prefix(at)?.strip_prefix('.')
}

/// The instances a body writes, by name: the calls whose numbers a reader may name.
fn calls(body: &[Stmt]) -> BTreeMap<&str, &Instance> {
    body.iter().filter_map(|st| match &st.kind {
        StmtKind::Instance(i) if !i.name.text.starts_with('#') => Some((i.name.text.as_str(), i)),
        _ => None,
    }).collect()
}

impl Walk<'_> {
    /// **Whether a path into an instance of `comp` names one of its numbers** (`top` of
    /// `shield.top`, `base.top` of `st.base.top`): a numeric formal of its component, a number its
    /// body defines, or, through an instance its body writes, one of that instance's — each read
    /// through the names the body gives groups (`through`), a group of its file and a group it is
    /// handed among them.  `None` where it names none: geometry, nothing, or what a number has no
    /// member for.
    pub(super) fn offers(&self, comp: &Component, parts: &[&str], depth: usize) -> Option<Offer> {
        if depth >= MAX_DEPTH {
            return None;
        }
        let defs = defined(comp);
        let path = parts.join(".");
        let formal = |m: &str| comp.formals.iter().find(|f| f.name.text == m);
        if let Some((text, _)) = defs.get(&path) {
            return Some(Offer { named: may_name(text), past: None });
        }
        if formal(&path).is_some_and(|f| f.ty.number()) {
            return Some(Offer { named: false, past: None });
        }
        if let Some(to) = through(&path, |n| defs.get(n).map(|(t, _)| t.as_str())) {
            return self.offers_named(comp, &to, depth + 1);
        }
        let (head, rest) = parts.split_first().filter(|(_, rest)| !rest.is_empty())?;
        if let Some(f) = formal(head) {
            // typed by an interface, it has what that declares
            let asked = f.ty == Ty::Group && self.formal_shape(comp, f).is_none_or(|shape| {
                let mut numbers = BTreeSet::new();
                shape.numbers("", &mut numbers);
                numbers.contains(&rest.join("."))
            });
            return asked.then_some(Offer { named: true, past: Some(path) });
        }
        let inst = calls(&comp.body).get(head).copied()?;
        let k = self.prog.resolve_component(&inst.component.text, comp.module).ok()?;
        let taken = &self.prog.components[k];
        let offer = self.offers(taken, rest, depth + 1)?;
        match offer.past.as_ref().map(|p| given_by(taken, inst, p)) {
            None => Some(offer),
            Some(None) => None,
            Some(Some(Given::Number)) => Some(Offer { named: true, past: None }),
            Some(Some(Given::Named(to))) => self.offers_named(comp, &to, depth + 1)
                .map(|o| Offer { named: true, ..o }),
        }
    }

    /// `offers`, of a path the body of `comp` writes: what the body does not name is its file's,
    /// whose numbers say whether it is one.
    fn offers_named(&self, comp: &Component, path: &str, depth: usize) -> Option<Offer> {
        let parts: Vec<&str> = path.split('.').collect();
        let own = comp.formals.iter().any(|f| f.name.text == parts[0])
            || names_made(&comp.body).any(|(n, _)| n == parts[0]);
        if own { self.offers(comp, &parts, depth) } else {
            Some(Offer { named: true, past: None })
        }
    }

    /// **What a body reads through a group it is given** (`top`, `base.top` of the group formal
    /// `at`, or of a member of it): each path a statement writes past it, or past a name the body
    /// gives it or a group in it (`d := post`), each a component it hands the group on to reads
    /// in turn, and each number the formal's interface asks for.  Names alone: which are numbers
    /// is the instance's to say (`offers`).
    pub(super) fn group_reads(&self, comp: &Component, at: &str, depth: usize)
        -> BTreeSet<String> {
        let mut out = BTreeSet::new();
        if depth >= MAX_DEPTH {
            return out;
        }
        let mut parts = at.split('.');
        let formal = parts.next().and_then(|n| comp.formals.iter().find(|f| f.name.text == n));
        let shape = formal.and_then(|f| self.formal_shape(comp, f));
        if let Some(shape) = parts.try_fold(shape, |s, m| Some(s?.group(m))).flatten() {
            shape.numbers("", &mut out);
        }
        // the group and each name the body gives it or a group in it (`d := post`, `e := {b:
        // post.base}`, and a name for one of those), with where in it that is: ``, `base`
        let mut named: Vec<(String, String)> = vec![(at.to_string(), String::new())];
        let within = |named: &[(String, String)], path: &str| named.iter().find_map(|(n, of)| {
            let rest = if path == n { "" } else { past(path, n)? };
            Some([of.as_str(), rest].into_iter().filter(|p| !p.is_empty()).collect::<Vec<_>>()
                .join("."))
        });
        let mut left: Vec<(String, String)> = defined(comp).into_iter()
            .filter(|(_, (t, _))| is_reference(t)).map(|(n, (t, _))| (n, t.trim().to_string()))
            .collect();
        loop {
            let found: Vec<(String, String)> = left.iter()
                .filter_map(|(n, t)| Some((n.clone(), within(&named, t)?))).collect();
            if found.is_empty() { break; }
            left.retain(|(_, t)| within(&named, t).is_none());
            named.extend(found);
        }
        // what of the group a path reads, past the group itself
        let read = |path: &str| within(&named, path).filter(|r| !r.is_empty());
        for st in &comp.body {
            if let Some(text) = self.prog.span_text(st.span) {
                for u in crate::syntax::name_uses(text) {
                    let path: Vec<&str> = u.parts.iter().map(|(p, _)| p.as_str()).collect();
                    let path = path.join(".");
                    out.extend(read(&path));
                }
            }
            let StmtKind::Instance(inst) = &st.kind else { continue };
            let Ok(k) = self.prog.resolve_component(&inst.component.text, comp.module) else {
                continue;
            };
            let taker = &self.prog.components[k];
            for (place, r) in handed(taker, inst) {
                let path = crate::syntax::ref_text(r);
                // the group itself or one in it, or a group of the body's with it as a member
                if within(&named, &path).is_none()
                    && !named.iter().any(|(n, _)| past(n, &path).is_some()) {
                    continue;
                }
                out.extend(self.group_reads(taker, &place, depth + 1).iter()
                    .filter_map(|m| read(&format!("{path}.{m}"))));
            }
        }
        out
    }

    /// Which of `given`, the numbers `comp` is handed in groups by the path its body reads each by
    /// (`post.top`), its number `member` is worked out from.
    pub(super) fn member_reads<'g>(&self, comp: &Component, member: &str,
                                   given: impl Iterator<Item = &'g String> + Clone)
        -> BTreeSet<&'g String> {
        let defs = defined(comp);
        let calls = calls(&comp.body);
        let mut out = BTreeSet::new();
        let mut seen: BTreeSet<String> = BTreeSet::new();
        let mut left = vec![member.to_string()];
        while let Some(name) = left.pop() {
            if !seen.insert(name.clone()) {
                continue;
            }
            // a number, a whole group, or a number past a name for one
            out.extend(given.clone().filter(|g| **g == name || past(g, &name).is_some()));
            let mut texts_of: Vec<String> = defs.get(&name).map(|(t, _)| t.clone())
                .into_iter().collect();
            for (at, rest) in beginnings(&name) {
                if let Some((t, _)) = defs.get(at) {
                    texts_of.push(match is_reference(t) {
                        true => format!("{}.{rest}", t.trim()),
                        false => t.clone(),
                    });
                }
            }
            texts_of.extend(defs.iter().filter(|(n, _)| past(n, &name).is_some())
                .map(|(_, (t, _))| t.clone()));
            if let Some(inst) = calls.get(super::values::head(&name)) {
                texts(&inst.args, &mut texts_of);
            }
            for t in texts_of {
                left.extend(expr::parse_in(t.trim(), self.units).map(|p| p.body.deps())
                    .unwrap_or_default());
            }
        }
        out
    }

    /// **`member` of the instance `inst`**, a call written in a body whose numbers are `vals`
    /// (`scope`'s): the number its call gives the formal of that name, or the number its body
    /// defines by it, worked out from the call — or why it cannot be.
    pub(super) fn instance_value(
        &mut self,
        inst: &Instance,
        member: &str,
        vals: &Vals,
        scope: &Scope,
    ) -> Result<Aff, String> {
        // a body of the file being worked out reads the constants worked out so far, which a
        // definition reading it waits for (`call_reads`); any other file's are all known
        let table = if scope.closed {
            self.file_numbers(scope.module).0
        } else {
            let mut own = vals.under("");
            let called = self.called_numbers(scope.module, |x| own.get(x).cloned());
            own.extend(called);
            own.retain(|_, v| v.free.is_none());
            let mut own = Vals::of(own);
            vals.failures().for_each(|n| own.fail(n.clone()));
            Rc::new(own)
        };
        let constants = Constants { module: scope.module, table };
        self.member_of(inst, member, vals, &constants, scope.prefix(), 0)
    }

    /// `instance_value`, for a call written under `prefix` in the file whose constants are
    /// `constants`: one level of what may be a body read from inside another read so.
    fn member_of(
        &mut self,
        inst: &Instance,
        member: &str,
        vals: &Vals,
        constants: &Constants,
        prefix: &str,
        depth: usize,
    ) -> Result<Aff, String> {
        if depth >= MAX_DEPTH {
            return Err(format!("`{member}` is read through instances nested too deep"));
        }
        let k = self.prog.resolve_component(&inst.component.text, constants.module)?;
        let comp = &self.prog.components[k];
        let (given, failed) = self.call_numbers(comp, inst, vals, prefix, true);
        if let Some((_, e)) = failed.into_iter().next() {
            return Err(e);
        }
        if comp.formals.iter().any(|f| f.ty.number() && f.name.text == member) {
            return given.get(member).cloned()
                .ok_or_else(|| format!("`{member}` is given nothing"));
        }
        let constants = match comp.module == constants.module {
            true => constants.clone(),
            false => Constants { module: comp.module, table: self.file_numbers(comp.module).0 },
        };
        // as the walk of the body binds them (`walk_instance`, `body`)
        let mut table = Vals::over_with(constants.table.clone(), given);
        comp.formals.iter().for_each(|f| table.bind(&f.name.text));
        bind_names(&comp.body, &mut table);
        let mut read = Read {
            key: format!("{prefix}{}.", inst.name.text),
            table,
            defs: defined(comp),
            calls: calls(&comp.body),
            constants,
            busy: BTreeSet::new(),
            whole: BTreeSet::new(),
        };
        self.worked(&mut read, member, depth)
    }

    /// One number of a body read from outside, and first each of its own it reads.
    fn worked(&mut self, read: &mut Read, name: &str, depth: usize) -> Result<Aff, String> {
        if depth >= MAX_DEPTH {
            return Err(format!("`{name}` is read through names nested too deep"));
        }
        if let Some(a) = read.table.own().get(name) {
            return Ok(a.clone());
        }
        if !read.busy.insert(name.to_string()) {
            return Err(format!("`{name}` is defined in terms of itself"));
        }
        let worked = self.work(read, name, depth);
        // one that did not work out is not being worked out, and is asked for again
        read.busy.remove(name);
        worked
    }

    /// `worked`, of a number the body's own table, which hides its file's, has not.
    fn work(&mut self, read: &mut Read, name: &str, depth: usize) -> Result<Aff, String> {
        let a = match read.defs.get(name).cloned() {
            Some((text, ty)) => {
                self.ready(read, &text, depth)?;
                let own = format!("{}{name}", read.key);
                let a = super::values::value_minted(&text, &read.table, self.units, &own)?;
                match ty {
                    Some(ty) => typed(a, ty, name)?,
                    None => a,
                }
            }
            None => match through(name, |n| read.defs.get(n).map(|(t, _)| t.as_str())) {
                // read through a name the body gives a group, its own, its file's or one it is
                // handed, or an instance's
                Some(to) => self.named_number(read, &to, depth)?,
                None => self.inner_number(read, name, depth)?,
            },
        };
        read.table.insert(name.to_string(), a.clone());
        Ok(a)
    }

    /// The number `to` names where the body reads it: one in force, or one worked out first.
    fn named_number(&mut self, read: &mut Read, to: &str, depth: usize) -> Result<Aff, String> {
        match read.table.get(to) {
            Some(a) => Ok(a.clone()),
            None => self.worked(read, to, depth + 1),
        }
    }

    /// A number of an instance the body writes, read through it in turn, once what its call
    /// reads of the body is worked out.
    fn inner_number(&mut self, read: &mut Read, name: &str, depth: usize) -> Result<Aff, String> {
        let inner = name.split_once('.')
            .and_then(|(head, rest)| Some((*read.calls.get(head)?, rest)));
        let Some((inst, rest)) = inner else {
            return Err(format!("`{name}` is not a number here — nothing in scope gives it one"));
        };
        // one of a group the call hands it is that group's, read here
        let k = self.prog.resolve_component(&inst.component.text, read.constants.module)?;
        let comp = &self.prog.components[k];
        let parts: Vec<&str> = rest.split('.').collect();
        let past = self.offers(comp, &parts, depth).and_then(|o| o.past);
        if let Some(Given::Named(to)) = past.and_then(|p| given_by(comp, inst, &p)) {
            return self.named_number(read, &to, depth);
        }
        let mut given = Vec::new();
        texts(&inst.args, &mut given);
        for text in given {
            self.ready(read, &text, depth)?;
        }
        let key = read.key.clone();
        self.member_of(inst, rest, &read.table, &read.constants, &key, depth + 1)
    }

    /// Each number of the body a text reads, worked out first: one it defines, or one of an
    /// instance it writes, or each of a group it writes and the text names whole (`Part(dims)`);
    /// and one read through a name it gives a group (`d := s`), the group's.
    fn ready(&mut self, read: &mut Read, text: &str, depth: usize) -> Result<(), String> {
        let deps = expr::parse_in(text.trim(), self.units).map(|p| p.body.deps())
            .unwrap_or_default();
        for dep in deps {
            let head = dep.split_once('.').map(|(h, _)| h);
            if read.defs.contains_key(&dep) || head.is_some_and(|h| read.calls.contains_key(h)) {
                self.worked(read, &dep, depth)?;
                continue;
            }
            if read.table.has(&dep) {
                continue;
            }
            self.whole(read, &dep, depth)?;
            let to = through(&dep, |n| read.defs.get(n).map(|(t, _)| t.as_str()));
            let Some(to) = to else { continue };
            // geometry and a group are read so too, and are no number: what reads them says it
            if let Err(e) = self.worked(read, &dep, depth) {
                if read.defs.contains_key(&to) {
                    return Err(e);
                }
            }
        }
        Ok(())
    }

    /// The numbers of the group `at`, which a text names whole, in the table under its name:
    /// each the body writes it, and those of a group it or a member of it names (`through`).
    fn whole(&mut self, read: &mut Read, at: &str, depth: usize) -> Result<(), String> {
        if depth >= MAX_DEPTH || !read.whole.insert(at.to_string()) {
            return Ok(());
        }
        let under = format!("{at}.");
        let members: Vec<(String, bool)> = read.defs.iter().filter(|(k, _)| k.starts_with(&under))
            .map(|(k, (t, _))| (k.clone(), may_name(t))).collect();
        for (m, named) in members {
            match self.worked(read, &m, depth) {
                // a member naming geometry is no number, and one naming a group is its numbers
                Err(_) if named => self.whole(read, &m, depth + 1)?,
                done => drop(done?),
            }
        }
        let text_of = |n: &str| read.defs.get(n).map(|(t, _)| t.as_str());
        let to = text_of(at).filter(|t| is_reference(t)).map(|t| t.trim().to_string())
            .or_else(|| through(at, text_of));
        if let Some(to) = to {
            self.whole(read, &to, depth + 1)?;
            let mut numbers = BTreeMap::new();
            copy_members(&read.table, &to, at, &mut numbers);
            if read.table.own().len() + numbers.len() >= MAX_FLAT {
                return Err("group expansion is too large".into());
            }
            numbers.into_iter().for_each(|(k, v)| read.table.insert(k, v));
        }
        Ok(())
    }
}
