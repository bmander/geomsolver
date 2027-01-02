//! **Sets that go round** (#1932): `a := { q | q not in b }` and `b := { q | q not in a }` say
//! nothing of any point, each handing the question to the other.  Every walk that follows a set to
//! the sets it is made of — a use expanded in rounds, a distance taken through the outside of a
//! set to that set (`Walk::reach_across`) — would go round such a ring, so it is found once, where
//! every name is known and before any use is expanded (`Walk::set_rings`), and no walk is asked to
//! look for it.
//!
//! A set reads another where its body names it at all: in a relation, a measurement, a quantifier,
//! a set written in place in it, what a block runs over, and what a call or a defined word in it
//! reads of what it is given.  What its body binds or declares itself is its own; a block not made
//! (`when` of numbers that do not hold) is not read.

use super::bindings::formals_of;
use super::expand::{Asked, Overs};
use super::sets::Site;
use super::table::Vals;
use super::values::{decided_all, value_aff, value_dim};
use super::{Scope, Walk, MAX_DEPTH, MAX_FLAT};
use crate::constraints::builtin_word;
use crate::program::{public_path, through, Code};
use crate::syntax::{ref_text, Arg, Block, BlockKind, Instance, InstVal, Kid, Member, OpArg, Ref,
                    Span, Stmt, StmtKind, Written};
use std::collections::{BTreeMap, BTreeSet, VecDeque};

/// What a reference names, as absolute names and what is read past each: several for what a block
/// calls its item, one a copy.
type Found = Vec<(String, Vec<String>)>;

/// What a point is put in or out of, for how many statements that comes to (`Walk::least`).
enum Of<'s> {
    Set(&'s str),
    Family(usize),
}

/// What a name in a body stands for: a reference as the set read writes it, or what was found.
enum Given {
    Ref(Ref),
    Found(Found),
}

/// Where a body is being read: what a name in it stands for, its numbers and its scope, and the
/// words it is read through, so one that applies itself is followed once, and none past the
/// `MAX_DEPTH` a use of it is applied to.
#[derive(Clone, Copy)]
struct At<'s> {
    given: &'s dyn Fn(&Ref) -> Given,
    vals: &'s Vals,
    scope: &'s Scope,
    words: &'s [usize],
}

/// A component called in a body, to be read: which, what its formals are given and its numbers,
/// and the call whose body called it (`Reading::calls`).
struct Call {
    comp: usize,
    given: BTreeMap<String, Given>,
    vals: Vals,
    of: Option<usize>,
}

/// One set's body being read for the sets it reads (`Walk::sets_read`).  A call is set aside and
/// its component's body read after, in a loop: families each calling the next are as deep as they
/// are many (#1971).
struct Reading<'r> {
    /// Where the set stands, which its names are read in.
    site: &'r Scope,
    alias: &'r BTreeMap<String, String>,
    sets: BTreeSet<String>,
    calls: Vec<Call>,
    /// The call whose body is being read.
    call: Option<usize>,
    /// The calls met, each by its component and what it is given: one met again reads the same.
    met: BTreeSet<String>,
}

impl Walk<'_> {
    /// **Each ring of sets, said once** (E041) at one of them, naming the others, used or not; and
    /// every set that is in one or reads one is broken (`SetState::broken`), so no use of it is
    /// expanded.  So is one no expansion would end at, for how many statements it comes to
    /// (`wide`, E103).
    pub(super) fn set_rings(&mut self, alias: &BTreeMap<String, String>) {
        // (the standard datums a body reads are noted as read by its uses, never here)
        let read = self.standard.read.borrow().clone();
        // (what a set made in another's expansion reads was read as the other's, through the calls
        // in its body: read again, families each calling the next would be as their square, #1971)
        let mut reads: BTreeMap<&str, BTreeSet<String>> = self.sets.made.iter()
            .map(|(abs, site)| (abs.as_str(), match site.in_a_use() {
                true => BTreeSet::new(),
                false => self.sets_read(site, alias),
            })).collect();
        let order = unwind(&mut reads);
        let wide = self.wide(&order, alias);
        *self.standard.read.borrow_mut() = read;
        if reads.is_empty() && wide.is_empty() {
            return;
        }
        // said of a set the document names before one of an instance's or a module's, whose text
        // others share, and of the first written
        let mut order: Vec<&str> = reads.keys().copied().collect();
        order.sort_by_key(|abs| {
            let at = self.sets.made[*abs].at();
            (abs.contains('#'), !self.prog.owns(at), abs.matches('.').count(), at.lo)
        });
        let mut said: BTreeSet<&str> = BTreeSet::new();
        let mut found = Vec::new();
        for abs in order {
            if said.contains(abs) {
                continue;
            }
            let Some(ring) = round(abs, &reads) else { continue };
            said.extend(&ring);
            let others: Vec<String> = ring[1..].iter().filter(|n| !n.contains('#'))
                .map(|n| public_path(n)).collect();
            found.push((self.sets.made[abs].at(), format!("`{}` is defined in terms of itself{}",
                                                          public_path(abs), through(&others))));
        }
        let broken: Vec<String> = reads.keys().map(|n| n.to_string())
            .chain(wide.iter().map(|(n, _)| n.to_string())).collect();
        let many: Vec<(Span, String)> = wide.iter().filter(|(_, first)| *first).map(|(abs, _)| {
            let name = crate::vocab::said_path(abs)
                .map_or_else(|| "the set made here".to_string(), |n| format!("`{n}`"));
            (self.sets.made[*abs].at(), format!("{name} comes to more than {MAX_FLAT} statements \
                once the sets it is defined over are expanded, each as often as it is named"))
        }).collect();
        self.sets.broken.extend(broken);
        for (at, why) in many {
            self.once(Code::E103, at, why);
        }
        found.sort_by_key(|(at, _)| (at.lo, at.hi));
        for (at, why) in found {
            self.once(Code::E041, at, why);
        }
    }

    /// **The sets that come to more than `MAX_FLAT` statements** (#1951), and whether each is over
    /// none that does: `order` every set in no ring, after those it reads.  A set used twice by
    /// each of the next is used twice as often at every one, so an expansion would only find out at
    /// its last statement.  What is counted is no more than it makes (`least`).
    fn wide<'r>(&self, order: &[&'r str], alias: &BTreeMap<String, String>)
        -> Vec<(&'r str, bool)> {
        let mut comes_to: BTreeMap<&str, usize> = BTreeMap::new();
        let mut families: BTreeMap<usize, usize> = BTreeMap::new();
        let mut wide = Vec::new();
        for &abs in order {
            let site = &self.sets.made[abs];
            let mut first = true;
            let n = if site.scope().edges() || self.shell_members(abs, alias).is_some() {
                1
            } else {
                let body = &site.lit().body;
                let bound = [site.lit().bound.text.as_str()];
                self.least_called(body, site.scope().module, alias, &mut families);
                self.least(body, &bound, site.scope(), alias, &mut |to| match to {
                    Of::Set(to) => {
                        let n = comes_to.get(to).copied().unwrap_or(1);
                        first &= n <= MAX_FLAT;
                        n
                    }
                    Of::Family(k) => families.get(&k).copied().unwrap_or(1),
                })
            };
            if n > MAX_FLAT {
                wide.push((abs, first));
            }
            comes_to.insert(abs, n);
        }
        wide
    }

    /// The fewest statements a use of each family `body` calls comes to, those its own body calls
    /// first, into `of`: in a loop, since families each calling the next are as deep as they are
    /// many (#1971).  One in terms of itself comes to what it does `MAX_DEPTH` within itself, where
    /// it is ended (`Walk::without_end`).
    fn least_called(&self, body: &[Stmt], module: Option<usize>, alias: &BTreeMap<String, String>,
                    of: &mut BTreeMap<usize, usize>) {
        let calls = |body: &[Stmt], module| {
            let mut out = Vec::new();
            let mut left: Vec<&Stmt> = body.iter().collect();
            while let Some(st) = left.pop() {
                match &st.kind {
                    StmtKind::Set(s) => left.extend(&s.lit.body),
                    StmtKind::Instance(i) => out.extend(
                        self.prog.resolve_component(&i.component.text, module).ok()),
                    _ => {}
                }
            }
            out
        };
        let comes_to = |k: usize, of: &BTreeMap<usize, usize>| {
            let comp = &self.prog.components[k];
            let sc = Scope { module: comp.module, closed: true, ..Scope::default() };
            comp.set.as_ref().map_or(1, |lit| {
                self.least(&lit.body, &[&lit.bound.text], &sc, alias, &mut |to| match to {
                    Of::Family(k) => of.get(&k).copied().unwrap_or(1),
                    Of::Set(_) => 1,
                })
            })
        };
        let mut waiting: Vec<(usize, bool)> =
            calls(body, module).into_iter().map(|k| (k, false)).collect();
        let mut order: Vec<usize> = Vec::new();
        let mut met: BTreeSet<usize> = BTreeSet::new();
        let mut round = false;
        while let Some((k, read)) = waiting.pop() {
            if read {
                let n = comes_to(k, of);
                of.insert(k, n);
                order.push(k);
            } else if !of.contains_key(&k) && met.insert(k) {
                let comp = &self.prog.components[k];
                waiting.push((k, true));
                let body = comp.set.as_ref().map_or(&[][..], |lit| &lit.body[..]);
                waiting.extend(calls(body, comp.module).into_iter().map(|k| (k, false)));
            } else {
                // one begun and not ended is around this call of it
                round |= !of.contains_key(&k) && waiting.contains(&(k, true));
            }
        }
        for _ in 0..if round { MAX_DEPTH } else { 0 } {
            for &k in &order {
                let n = comes_to(k, of);
                of.insert(k, n);
            }
        }
    }

    /// The fewest statements a use of a set whose body is `body` comes to: one for each relation
    /// or measurement, and for a point put in or out of another set, or of a family called there,
    /// that one's own (`of`).  A block may make nothing.
    fn least(&self, body: &[Stmt], bound: &[&str], sc: &Scope, alias: &BTreeMap<String, String>,
             of: &mut dyn FnMut(Of) -> usize) -> usize {
        let mut own: Vec<&str> = bound.to_vec();
        own.extend(body.iter().filter_map(|st| st.kind.bound_name()).map(|n| n.text.as_str()));
        let mut all = 0usize;
        for st in body {
            let w = match &st.kind {
                StmtKind::Relation(rel) => rel.form.written(),
                StmtKind::Measured(_) => None,
                _ => continue,
            };
            let put = w.filter(|w| w.ops.len() == 2
                && matches!(w.word.text.as_str(), "coincident" | "inside" | "outside"));
            let n = put.and_then(|w| {
                let r = &w.ops[1];
                let here = body.iter().find_map(|st| match &st.kind {
                    StmtKind::Set(s) if s.name.text == r.root.text => Some(&s.lit),
                    _ => None,
                });
                if let Some(lit) = here {
                    own.push(&lit.bound.text);
                    let n = self.least(&lit.body, &own, sc, alias, of);
                    own.pop();
                    return Some(n);
                }
                let called = body.iter().find_map(|st| match &st.kind {
                    StmtKind::Instance(i) if i.name.text == r.root.text && r.path.is_empty() =>
                        self.prog.resolve_component(&i.component.text, sc.module).ok(),
                    _ => None,
                });
                if let Some(k) = called {
                    return Some(of(Of::Family(k)));
                }
                if own.contains(&r.root.text.as_str()) {
                    return None;
                }
                let (abs, rest) = self.look(alias).raw(r, sc)?;
                (rest.is_empty() && self.sets.made.contains_key(&abs)).then(|| of(Of::Set(&abs)))
            });
            all = all.saturating_add(n.unwrap_or(1).max(1));
        }
        all
    }

    /// The sets the body of the set at `site` reads, by absolute name.
    fn sets_read(&self, site: &Site, alias: &BTreeMap<String, String>) -> BTreeSet<String> {
        // (a face's of a solid reads its solid, whose own ring is the solid's to say)
        if site.scope().edges() {
            return BTreeSet::new();
        }
        let sc = site.scope();
        let mut out = Reading { site: sc, alias, sets: BTreeSet::new(), calls: Vec::new(),
                                call: None, met: BTreeSet::new() };
        let given = |r: &Ref| Given::Ref(r.clone());
        let at = At { given: &given, vals: &sc.vals, scope: sc, words: &[] };
        self.body_reads(&site.lit().body, &[&site.lit().bound.text], at, &mut out);
        let mut next = 0;
        while let Some(call) = out.calls.get_mut(next).filter(|_| next < MAX_FLAT) {
            let (given, vals) = (std::mem::take(&mut call.given), std::mem::take(&mut call.vals));
            let comp = &self.prog.components[call.comp];
            out.call = Some(next);
            next += 1;
            let scope = Scope { module: comp.module, closed: true, ..Scope::default() };
            let given = |r: &Ref| self.handed(&given, r);
            let at = At { given: &given, vals: &vals, scope: &scope, words: &[] };
            match &comp.set {
                Some(lit) => self.body_reads(&lit.body, &[&lit.bound.text], at, &mut out),
                None => self.body_reads(&comp.body, &[], at, &mut out),
            }
        }
        out.sets
    }

    /// What `r` is, read `at`.
    fn stands_at(&self, r: &Ref, at: At, out: &Reading) -> Found {
        match (at.given)(r) {
            Given::Ref(r) => self.look(out.alias).raw(&r, out.site).into_iter().collect(),
            Given::Found(found) => found,
        }
    }

    /// `r` of a definition's body, `given` its names: what its root is given, and what is read past
    /// that; nothing, where it is no name given.
    fn handed(&self, given: &BTreeMap<String, Given>, r: &Ref) -> Given {
        match given.get(r.root.text.as_str()) {
            Some(Given::Ref(of)) => {
                let mut of = of.clone();
                of.path.extend(r.path.iter().cloned());
                Given::Ref(of)
            }
            Some(Given::Found(of)) => Given::Found(self.past(of, r)),
            None => Given::Found(Found::new()),
        }
    }

    /// What `r` names, its root each of `of`.
    fn past(&self, of: &Found, r: &Ref) -> Found {
        let past: Vec<String> = ref_text(r).split('.').skip(1).map(String::from).collect();
        of.iter().map(|(abs, rest)| match past.is_empty() || !rest.is_empty() {
            true => (abs.clone(), [&rest[..], &past[..]].concat()),
            false => self.part(abs, &past),
        }).collect()
    }

    /// The sets `body` reads, `bound` the names bound around it beside its own.
    fn body_reads(&self, body: &[Stmt], bound: &[&str], at: At, out: &mut Reading) {
        let mut own: BTreeSet<&str> = bound.iter().copied().collect();
        own.extend(body.iter().filter_map(|st| st.kind.bound_name()).map(|n| n.text.as_str()));
        let given = |r: &Ref| match own.contains(r.root.text.as_str()) {
            true => Given::Found(Found::new()),
            false => (at.given)(r),
        };
        let at = At { given: &given, ..at };
        for st in body {
            match &st.kind {
                StmtKind::Relation(rel) => if let Some(w) = rel.form.written() {
                    refs_of(w).into_iter().for_each(|r| self.note(r, at, out));
                    self.word_reads(w, at, out);
                },
                StmtKind::Measured(m) => m.refs().into_iter().for_each(|r| self.note(r, at, out)),
                StmtKind::Chain(c) => c.links.iter().for_each(|r| self.note(r, at, out)),
                StmtKind::Decl(d) => {
                    d.children.iter().flatten().flat_map(Kid::refs)
                        .chain(d.membership.plane()).chain(d.membership.also())
                        .for_each(|r| self.note(r, at, out));
                }
                StmtKind::Set(s) => {
                    self.body_reads(&s.lit.body, &[&s.lit.bound.text], at, out);
                }
                StmtKind::Block(b) if self.block_made(b, at) => self.block_reads(b, at, out),
                StmtKind::Instance(i) => self.called_reads(i, at, out),
                _ => {}
            }
        }
    }

    /// The set `r` names, or one it names the surface or the ends of: a number or a point read
    /// past a set (`a.r`, `a.center`) is what the set was given.
    fn note(&self, r: &Ref, at: At, out: &mut Reading) {
        let found = self.stands_at(r, at, out);
        out.sets.extend(found.into_iter()
            .filter(|(abs, rest)| self.sets.made.contains_key(abs)
                && rest.first().is_none_or(|m| Member::of(m).is_some()))
            .map(|(abs, _)| abs));
    }

    /// Whether a block makes anything: not a `when` whose condition does not hold, nor a count of
    /// none.  One only the solved drawing decides is the walk's to read.
    fn block_made(&self, b: &Block, at: At) -> bool {
        if b.kind == BlockKind::When {
            let over = Overs::default();
            let names = Asked::new(self, at.scope, None, &over, true);
            return decided_all(&[&b.count], at.vals, at.scope, self.units, &names)
                .is_ok_and(|held| held.iter().all(super::Truth::value));
        }
        b.over.is_some() || b.items.is_some()
            || value_dim(&b.count, at.vals, self.units).is_ok_and(|(n, _)| n >= 1.0)
    }

    /// What a block's body reads, what it calls its item each thing it runs over.
    fn block_reads(&self, b: &Block, at: At, out: &mut Reading) {
        let mut items: BTreeMap<&str, Found> = BTreeMap::new();
        for (var, r) in b.over.iter().flat_map(|o| o.walks()) {
            // a list's items by place, or what is walked
            let of = self.stands_at(r, at, out).into_iter().flat_map(|(abs, rest)| {
                let list: Found = (0..).map_while(|k| out.alias.get(&format!("{abs}.{k}")))
                    .map(|to| (to.clone(), Vec::new())).collect();
                if list.is_empty() { vec![(abs, rest)] } else { list }
            }).collect();
            items.insert(&var.text, of);
        }
        if let Some(list) = &b.items {
            let of = list.list.iter().filter_map(|i| match &i.value {
                InstVal::Ref(r) => Some(self.stands_at(r, at, out)),
                _ => None,
            }).flatten().collect();
            items.insert(&list.var.text, of);
        }
        let given = |r: &Ref| match items.get(r.root.text.as_str()) {
            Some(of) => Given::Found(self.past(of, r)),
            None => (at.given)(r),
        };
        let bound: Vec<&str> = b.binder.iter().map(|n| n.text.as_str()).collect();
        self.body_reads(&b.body, &bound, At { given: &given, ..at }, out);
    }

    /// What `past` names past `abs`: the longest of it that is a set, and what is left.
    fn part(&self, abs: &str, past: &[String]) -> (String, Vec<String>) {
        (0..=past.len()).rev().map(|n| (std::iter::once(abs).chain(past[..n].iter()
            .map(String::as_str)).collect::<Vec<_>>().join("."), past[n..].to_vec()))
            .find(|(k, _)| self.sets.made.contains_key(k))
            .unwrap_or_else(|| (abs.to_string(), past.to_vec()))
    }

    /// A call in a body (`q in Out(b)`), set aside to be read (`Reading::calls`): it reads what its
    /// component's body does, each formal what it is given.
    fn called_reads(&self, inst: &Instance, at: At, out: &mut Reading) {
        let Ok(k) = self.prog.resolve_component(&inst.component.text, at.scope.module) else {
            return;
        };
        let comp = &self.prog.components[k];
        let mut given: BTreeMap<String, Given> = BTreeMap::new();
        let mut vals = Vals::default();
        let mut refs = Vec::new();
        for (formal, a) in formals_of(comp, inst) {
            let Some(f) = formal else { continue };
            let text = match &a.value {
                InstVal::Expr(t) => t.clone(),
                InstVal::Ref(r) => {
                    given.insert(f.name.text.clone(), (at.given)(r));
                    refs.push(r);
                    ref_text(r)
                }
                _ => continue,
            };
            if let Some(v) = f.ty.number().then(|| value_aff(&text, at.vals, self.units).ok())
                .flatten() {
                vals.insert(f.name.text.clone(), v);
            }
        }
        for f in &comp.formals {
            let text = f.default.as_ref().filter(|_| !vals.contains_key(&f.name.text));
            if let Some(v) = text.and_then(|(t, _)| value_aff(t, &vals, self.units).ok()) {
                vals.insert(f.name.text.clone(), v);
            }
        }
        // a family that calls itself reads what it did the first time, of what it is given now
        if std::iter::successors(out.call, |&c| out.calls[c].of).any(|c| out.calls[c].comp == k) {
            return refs.into_iter().for_each(|r| self.note(r, at, out));
        }
        let said: Vec<String> = given.iter().map(|(f, g)| match g {
            Given::Ref(r) => format!("{f}: {}", ref_text(r)),
            Given::Found(found) => format!("{f}: {found:?}"),
        }).collect();
        if out.met.insert(format!("{k} {said:?} {:?}", vals.own())) {
            out.calls.push(Call { comp: k, given, vals, of: out.call });
        }
    }

    /// What a relation in a word a file defines reads past its operands (`q within k`, whose body
    /// reads `k.a`).
    fn word_reads(&self, w: &Written, at: At, out: &mut Reading) {
        if builtin_word(&w.word.text, w.fixity) || at.words.len() >= MAX_DEPTH {
            return;
        }
        let Some(k) = self.prog.resolve_word(&w.word.text, w.fixity, at.scope.module) else {
            return;
        };
        if at.words.contains(&k) {
            return;
        }
        let def = &self.prog.words[k];
        let given: BTreeMap<String, Given> = def.operands.iter().map(|n| n.text.clone())
            .zip(w.ops.iter().map(|r| (at.given)(r))).collect();
        let scope = Scope { module: def.module, closed: true, ..Scope::default() };
        let words = [at.words, &[k]].concat();
        let given = |r: &Ref| self.handed(&given, r);
        let inner = At { given: &given, vals: &Vals::default(), scope: &scope, words: &words };
        self.body_reads(&def.body, &[], inner, out);
    }
}

/// What a relation names: its operands, its arguments and what its quantifiers range over.
fn refs_of(w: &Written) -> Vec<&Ref> {
    let args = w.args.iter().filter_map(|a| match a {
        OpArg::Ent(r) | OpArg::Named(_, Arg::Ref(r)) | OpArg::Slot { arg: Arg::Ref(r), .. }
        | OpArg::Some { domain: r, .. } => Some(r),
        _ => None,
    });
    w.ops.iter().chain(args).collect()
}

/// `reads` less every set that leads to no ring: one that reads none left, again and again.  Those,
/// each after every one it reads.
fn unwind<'r>(reads: &mut BTreeMap<&'r str, BTreeSet<String>>) -> Vec<&'r str> {
    let mut order = Vec::new();
    let mut read_by: BTreeMap<String, Vec<&str>> = BTreeMap::new();
    for (&set, of) in reads.iter() {
        of.iter().for_each(|o| read_by.entry(o.clone()).or_default().push(set));
    }
    let mut left: BTreeMap<&str, usize> = reads.iter().map(|(&s, of)| (s, of.len())).collect();
    let mut done: Vec<&str> = left.iter().filter(|(_, &n)| n == 0).map(|(&s, _)| s).collect();
    while let Some(set) = done.pop() {
        reads.remove(set);
        order.push(set);
        for &by in read_by.get(set).into_iter().flatten() {
            let n = left.get_mut(by).expect("a set that reads one");
            *n -= 1;
            if *n == 0 {
                done.push(by);
            }
        }
    }
    order
}

/// The shortest way from `set` back to itself, `set` first, or none.
fn round<'r>(set: &'r str, reads: &'r BTreeMap<&str, BTreeSet<String>>) -> Option<Vec<&'r str>> {
    let mut from: BTreeMap<&str, &str> = BTreeMap::new();
    let mut next = VecDeque::from([set]);
    while let Some(at) = next.pop_front() {
        for to in reads.get(at).into_iter().flatten().map(String::as_str) {
            if to == set {
                let mut ring = vec![at];
                while ring[ring.len() - 1] != set {
                    ring.push(from[ring[ring.len() - 1]]);
                }
                ring.reverse();
                return Some(ring);
            }
            if reads.contains_key(to) && !from.contains_key(to) {
                from.insert(to, at);
                next.push_back(to);
            }
        }
    }
    None
}
