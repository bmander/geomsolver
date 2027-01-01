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

/// Where a body is being read: what a name in it is, its numbers and its scope, and the calls and
/// the words it is read through, so one that applies itself is followed once, and none past the
/// `MAX_DEPTH` a use of it is expanded to.
#[derive(Clone, Copy)]
struct At<'s> {
    find: &'s dyn Fn(&Ref) -> Found,
    vals: &'s Vals,
    scope: &'s Scope,
    within: &'s [Within],
}

#[derive(Clone, Copy, PartialEq)]
enum Within {
    Call(usize),
    Word(usize),
}

impl Walk<'_> {
    /// **Each ring of sets, said once** (E041) at one of them, naming the others, used or not; and
    /// every set that is in one or reads one is broken (`SetState::broken`), so no use of it is
    /// expanded.  So is one no expansion would end at, for how many statements it comes to
    /// (`wide`, E103).
    pub(super) fn set_rings(&mut self, alias: &BTreeMap<String, String>) {
        // (the standard datums a body reads are noted as read by its uses, never here)
        let read = self.standard.read.borrow().clone();
        let mut reads: BTreeMap<&str, BTreeSet<String>> = self.sets.made.iter()
            .map(|(abs, site)| (abs.as_str(), self.sets_read(site, alias))).collect();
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
            (self.sets.made[*abs].at(), format!("`{}` comes to more than {MAX_FLAT} statements once \
                the sets it is defined over are expanded, each as often as it is named",
                public_path(abs)))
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
        let mut wide = Vec::new();
        for &abs in order {
            let site = &self.sets.made[abs];
            let mut first = true;
            let n = if site.scope().edges() || self.shell_members(abs, alias).is_some() {
                1
            } else {
                self.least(&site.lit().body, &[&site.lit().bound.text], site.scope(), alias, &mut |to| {
                    let n = comes_to.get(to).copied().unwrap_or(1);
                    first &= n <= MAX_FLAT;
                    n
                })
            };
            if n > MAX_FLAT {
                wide.push((abs, first));
            }
            comes_to.insert(abs, n);
        }
        wide
    }

    /// The fewest statements a use of a set whose body is `body` comes to: one for each relation
    /// or measurement, and for a point put in or out of another set that set's own, `of` it by its
    /// absolute name.  A block may make nothing, and a call is read where it is made.
    fn least(&self, body: &[Stmt], bound: &[&str], sc: &Scope, alias: &BTreeMap<String, String>,
             of: &mut dyn FnMut(&str) -> usize) -> usize {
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
                if own.contains(&r.root.text.as_str()) {
                    return None;
                }
                let (abs, rest) = self.look(alias).raw(r, sc)?;
                (rest.is_empty() && self.sets.made.contains_key(&abs)).then(|| of(&abs))
            });
            all = all.saturating_add(n.unwrap_or(1).max(1));
        }
        all
    }

    /// The sets the body of the set at `site` reads, by absolute name.
    fn sets_read(&self, site: &Site, alias: &BTreeMap<String, String>) -> BTreeSet<String> {
        let mut out = BTreeSet::new();
        // (a face's of a solid reads its solid, whose own ring is the solid's to say)
        if site.scope().edges() {
            return out;
        }
        let sc = site.scope();
        let find = |r: &Ref| self.look(alias).raw(r, sc).into_iter().collect();
        let at = At { find: &find, vals: &sc.vals, scope: sc, within: &[] };
        self.body_reads(&site.lit().body, &[&site.lit().bound.text], at, alias, &mut out);
        out
    }

    /// The sets `body` reads, `bound` the names bound around it beside its own.
    fn body_reads(&self, body: &[Stmt], bound: &[&str], at: At, alias: &BTreeMap<String, String>,
                  out: &mut BTreeSet<String>) {
        let mut own: BTreeSet<&str> = bound.iter().copied().collect();
        own.extend(body.iter().filter_map(|st| st.kind.bound_name()).map(|n| n.text.as_str()));
        let find = |r: &Ref| match own.contains(r.root.text.as_str()) {
            true => Found::new(),
            false => (at.find)(r),
        };
        let at = At { find: &find, ..at };
        for st in body {
            match &st.kind {
                StmtKind::Relation(rel) => if let Some(w) = rel.form.written() {
                    refs_of(w).into_iter().for_each(|r| self.note(r, at, out));
                    self.word_reads(w, at, alias, out);
                },
                StmtKind::Measured(m) => m.refs().into_iter().for_each(|r| self.note(r, at, out)),
                StmtKind::Chain(c) => c.links.iter().for_each(|r| self.note(r, at, out)),
                StmtKind::Decl(d) => {
                    d.children.iter().flatten().flat_map(Kid::refs)
                        .chain(d.membership.plane()).chain(d.membership.also())
                        .for_each(|r| self.note(r, at, out));
                }
                StmtKind::Set(s) => {
                    self.body_reads(&s.lit.body, &[&s.lit.bound.text], at, alias, out);
                }
                StmtKind::Block(b) if self.block_made(b, at) => self.block_reads(b, at, alias, out),
                StmtKind::Instance(i) => self.called_reads(i, at, alias, out),
                _ => {}
            }
        }
    }

    /// The set `r` names, or one it names the surface or the ends of: a number or a point read
    /// past a set (`a.r`, `a.center`) is what the set was given.
    fn note(&self, r: &Ref, at: At, out: &mut BTreeSet<String>) {
        out.extend((at.find)(r).into_iter()
            .filter(|(abs, rest)| self.sets.made.contains_key(abs)
                && rest.first().is_none_or(|m| Member::of(m).is_some()))
            .map(|(abs, _)| abs));
    }

    /// Whether a block makes anything: not a `when` whose condition does not hold, nor a count of
    /// none.  One only the solved drawing decides is the walk's to read.
    fn block_made(&self, b: &Block, at: At) -> bool {
        if b.kind == BlockKind::When {
            let over = Overs::default();
            let names = Asked::new(self, at.scope, None, &over);
            return decided_all(&[&b.count], at.vals, at.scope, self.units, &names)
                .is_ok_and(|held| held.iter().all(super::Truth::value));
        }
        b.over.is_some() || b.items.is_some()
            || value_dim(&b.count, at.vals, self.units).is_ok_and(|(n, _)| n >= 1.0)
    }

    /// What a block's body reads, what it calls its item each thing it runs over.
    fn block_reads(&self, b: &Block, at: At, alias: &BTreeMap<String, String>,
                   out: &mut BTreeSet<String>) {
        let mut items: BTreeMap<&str, Found> = BTreeMap::new();
        for (var, r) in b.over.iter().flat_map(|o| o.walks()) {
            // a list's items by place, or what is walked
            let of = (at.find)(r).into_iter().flat_map(|(abs, rest)| {
                let list: Found = (0..).map_while(|k| alias.get(&format!("{abs}.{k}")))
                    .map(|to| (to.clone(), Vec::new())).collect();
                if list.is_empty() { vec![(abs, rest)] } else { list }
            }).collect();
            items.insert(&var.text, of);
        }
        if let Some(list) = &b.items {
            let of = list.list.iter().filter_map(|i| match &i.value {
                InstVal::Ref(r) => Some((at.find)(r)),
                _ => None,
            }).flatten().collect();
            items.insert(&list.var.text, of);
        }
        let find = |r: &Ref| match items.get(r.root.text.as_str()) {
            Some(of) => {
                let past: Vec<String> = ref_text(r).split('.').skip(1).map(String::from).collect();
                of.iter().map(|(abs, rest)| match past.is_empty() || !rest.is_empty() {
                    true => (abs.clone(), [&rest[..], &past[..]].concat()),
                    false => self.part(abs, &past),
                }).collect()
            }
            None => (at.find)(r),
        };
        let bound: Vec<&str> = b.binder.iter().map(|n| n.text.as_str()).collect();
        self.body_reads(&b.body, &bound, At { find: &find, ..at }, alias, out);
    }

    /// What `past` names past `abs`: the longest of it that is a set, and what is left.
    fn part(&self, abs: &str, past: &[String]) -> (String, Vec<String>) {
        (0..=past.len()).rev().map(|n| (std::iter::once(abs).chain(past[..n].iter()
            .map(String::as_str)).collect::<Vec<_>>().join("."), past[n..].to_vec()))
            .find(|(k, _)| self.sets.made.contains_key(k))
            .unwrap_or_else(|| (abs.to_string(), past.to_vec()))
    }

    /// What a call in a body (`q in Out(b)`) reads: what its component's body does, each formal
    /// what it is given.
    fn called_reads(&self, inst: &Instance, at: At, alias: &BTreeMap<String, String>,
                  out: &mut BTreeSet<String>) {
        if at.within.len() >= MAX_DEPTH {
            return;
        }
        let Ok(k) = self.prog.resolve_component(&inst.component.text, at.scope.module) else {
            return;
        };
        let comp = &self.prog.components[k];
        let mut given: BTreeMap<&str, &Ref> = BTreeMap::new();
        let mut vals = Vals::default();
        for (formal, a) in formals_of(comp, inst) {
            let Some(f) = formal else { continue };
            let text = match &a.value {
                InstVal::Expr(t) => t.clone(),
                InstVal::Ref(r) => {
                    given.insert(&f.name.text, r);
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
        if at.within.contains(&Within::Call(k)) {
            return given.values().for_each(|r| self.note(r, at, out));
        }
        let scope = Scope { module: comp.module, closed: true, ..Scope::default() };
        let within = [at.within, &[Within::Call(k)]].concat();
        let find = |r: &Ref| handed(&given, r).map_or_else(Found::new, |r| (at.find)(&r));
        let inner = At { find: &find, vals: &vals, scope: &scope, within: &within };
        match &comp.set {
            Some(lit) => self.body_reads(&lit.body, &[&lit.bound.text], inner, alias, out),
            None => self.body_reads(&comp.body, &[], inner, alias, out),
        }
    }

    /// What a relation in a word a file defines reads past its operands (`q within k`, whose body
    /// reads `k.a`).
    fn word_reads(&self, w: &Written, at: At, alias: &BTreeMap<String, String>,
                  out: &mut BTreeSet<String>) {
        if builtin_word(&w.word.text, w.fixity) || at.within.len() >= MAX_DEPTH {
            return;
        }
        let Some(k) = self.prog.resolve_word(&w.word.text, w.fixity, at.scope.module) else {
            return;
        };
        if at.within.contains(&Within::Word(k)) {
            return;
        }
        let def = &self.prog.words[k];
        let given: BTreeMap<&str, &Ref> =
            def.operands.iter().map(|n| n.text.as_str()).zip(&w.ops).collect();
        let scope = Scope { module: def.module, closed: true, ..Scope::default() };
        let within = [at.within, &[Within::Word(k)]].concat();
        let find = |r: &Ref| handed(&given, r).map_or_else(Found::new, |r| (at.find)(&r));
        let inner = At { find: &find, vals: &Vals::default(), scope: &scope, within: &within };
        self.body_reads(&def.body, &[], inner, alias, out);
    }
}

/// `r` of a definition's body as its caller writes it: what its root is given, and what is read
/// past that.
fn handed(given: &BTreeMap<&str, &Ref>, r: &Ref) -> Option<Ref> {
    let mut of = (*given.get(r.root.text.as_str())?).clone();
    of.path.extend(r.path.iter().cloned());
    Some(of)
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
