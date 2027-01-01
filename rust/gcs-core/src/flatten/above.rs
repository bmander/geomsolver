//! **What a statement is walked over stands above it, wherever it is written** (P2, #61 §3).  The
//! walk of a body reads most names once every one is known (`resolve`), and a few as it meets
//! them: the set a solid, an envelope or a meshing is of, the set or the chain a call is given,
//! and the chain a face family runs along.  Each of those is walked before what reads it, and
//! nothing else moves: a body whose statements read what is above them is walked as written.

use std::collections::BTreeMap;

use super::Walk;
use crate::model::EntKind;
use crate::syntax::{
    Arg, Component, InstVal, Instance, Kid, OpArg, Ref, Seg, SetLit, Stmt, StmtKind, Sweep, Ty,
};

impl Walk<'_> {
    /// `body`, a statement walked over another after it; `module` is the file it is written in,
    /// whose components its calls name.
    pub(super) fn walked_over<'b>(&self, body: &'b [Stmt], module: Option<usize>)
        -> Vec<&'b Stmt> {
        let mut at: BTreeMap<&str, usize> = BTreeMap::new();
        for (i, st) in body.iter().enumerate() {
            if let Some(name) = st.kind.bound_name() {
                at.entry(&name.text).or_insert(i);
            }
        }
        let over = Over { walk: self, body, at, module };
        let above: Vec<Vec<usize>> = (0..body.len()).map(|i| over.of(&body[i])).collect();
        if above.iter().enumerate().all(|(i, js)| js.iter().all(|&j| j <= i)) {
            return body.iter().collect();
        }
        let mut order = Vec::with_capacity(body.len());
        let mut met = vec![false; body.len()];
        for i in 0..body.len() {
            over.put(i, &above, &mut met, &mut order);
        }
        order.into_iter().map(|i| &body[i]).collect()
    }
}

struct Over<'w, 'a, 'b> {
    walk: &'w Walk<'a>,
    body: &'b [Stmt],
    at: BTreeMap<&'b str, usize>,
    module: Option<usize>,
}

impl<'a, 'b> Over<'_, 'a, 'b> {
    /// Statement `i` after all it is walked over; two walked over each other keep their places.
    /// (In a loop: a body may be a chain of thousands written last first, #1951.)
    fn put(&self, i: usize, above: &[Vec<usize>], met: &mut [bool], order: &mut Vec<usize>) {
        if std::mem::replace(&mut met[i], true) {
            return;
        }
        // each statement waiting, and how many of those above it are in
        let mut waiting = vec![(i, 0)];
        while let Some((at, k)) = waiting.last_mut() {
            match above[*at].get(*k) {
                Some(&j) => {
                    *k += 1;
                    if !std::mem::replace(&mut met[j], true) {
                        waiting.push((j, 0));
                    }
                }
                None => {
                    order.push(*at);
                    waiting.pop();
                }
            }
        }
    }

    /// The statements of the body `st` is walked over, and what those name that is read through
    /// them: a chain's links, and what a set written by hand is read by (`said`).
    fn of(&self, st: &Stmt) -> Vec<usize> {
        let mut found = Vec::new();
        self.reads(st, &mut found);
        let mut k = 0;
        while let Some(&j) = found.get(k) {
            k += 1;
            if found[..k - 1].contains(&j) {
                continue;
            }
            match &self.body[j].kind {
                StmtKind::Chain(c) => {
                    found.extend(c.links.iter().filter_map(|r| self.at.get(r.root.text.as_str())));
                }
                StmtKind::Set(set) => {
                    self.named(&set.lit, &mut found);
                    self.family(&set.lit, &mut found);
                    for r in super::said::turned_under(&set.lit) {
                        self.joint(r, &mut found);
                    }
                    for st in &set.lit.body {
                        if let StmtKind::Instance(inst) = &st.kind {
                            self.turned(inst, &mut found);
                        }
                    }
                }
                StmtKind::Instance(inst) => self.turned(inst, &mut found),
                _ => {}
            }
        }
        found
    }

    fn reads(&self, st: &Stmt, found: &mut Vec<usize>) {
        match &st.kind {
            StmtKind::Decl(d) => {
                if matches!(d.kind, EntKind::Solid | EntKind::Envelope | EntKind::Meshing) {
                    for r in d.children.iter().flatten().filter_map(Kid::as_ref) {
                        self.set(r, found);
                    }
                }
                if let Some(Sweep::Family(f)) = &d.sweep {
                    self.given(&f.instance, found);
                }
            }
            StmtKind::Instance(inst) => self.given(inst, found),
            StmtKind::Set(set) => self.family(&set.lit, found),
            StmtKind::Block(b) => b.body.iter().for_each(|st| self.reads(st, found)),
            _ => {}
        }
    }

    /// What a set that says a face family (`{ p | some s: p in Ring(axis, rims).f at s }`, #744) is
    /// walked over: what the station's call is given.
    fn family(&self, lit: &SetLit, found: &mut Vec<usize>) {
        if let Some((spec, _)) = super::said::family(lit) {
            self.given(&spec.instance, found);
        }
    }

    /// The set a reference names, or the instance whose body makes it.
    fn set(&self, r: &Ref, found: &mut Vec<usize>) {
        let Some(&j) = self.at.get(r.root.text.as_str()) else { return };
        let made = match &self.body[j].kind {
            StmtKind::Set(_) => true,
            StmtKind::Instance(inst) => {
                self.component(inst, self.module).is_some_and(|c| self.makes(c, &r.path))
            }
            _ => false,
        };
        if made {
            found.push(j);
        }
    }

    /// What a call is given that its body is walked over: a set, a chain or a closed path.
    fn given(&self, inst: &Instance, found: &mut Vec<usize>) {
        let paths = self.component(inst, self.module)
            .is_some_and(|c| c.formals.iter().any(|f| matches!(f.ty, Ty::Path)));
        for a in &inst.args {
            let InstVal::Ref(r) = &a.value else { continue };
            self.set(r, found);
            let path = self.at.get(r.root.text.as_str()).copied().filter(|&j| {
                paths && match &self.body[j].kind {
                    StmtKind::Chain(_) => true,
                    StmtKind::Decl(d) => d.kind == EntKind::Circle || d.close.is_some(),
                    // a chain an instance's body makes (`part.route`)
                    StmtKind::Instance(_) => !r.path.is_empty(),
                    _ => false,
                }
            });
            found.extend(path);
        }
    }

    /// Everything a set's body names in the body it stands in.
    fn named(&self, lit: &SetLit, found: &mut Vec<usize>) {
        for st in &lit.body {
            match &st.kind {
                StmtKind::Relation(rel) => {
                    let Some(w) = rel.form.written() else { continue };
                    let args = w.args.iter().filter_map(|a| match a {
                        OpArg::Ent(r) | OpArg::Named(_, Arg::Ref(r)) => Some(r),
                        _ => None,
                    });
                    found.extend(w.ops.iter().chain(args)
                        .filter_map(|r| self.at.get(r.root.text.as_str())));
                }
                StmtKind::Set(inner) => self.named(&inner.lit, found),
                StmtKind::Instance(inst) => found.extend(inst.args.iter().filter_map(|a| {
                    match &a.value {
                        InstVal::Ref(r) => self.at.get(r.root.text.as_str()),
                        _ => None,
                    }
                })),
                _ => {}
            }
        }
    }

    /// What a call of a set family that turns a face under a frame it is given is read by (`said`).
    fn turned(&self, inst: &Instance, found: &mut Vec<usize>) {
        let Some(comp) = self.component(inst, self.module) else { return };
        let Some(lit) = &comp.set else { return };
        let bind = super::said::binding(comp, inst);
        for r in super::said::turned_under(lit) {
            if let Some(super::said::Bound::Ref(r, _)) = bind(r) {
                self.joint(&r, found);
            }
        }
    }

    /// The statements that hold the joint of the frame `r` names, the frame its body's, and what
    /// they name: which line it turns about (`Walk::turning`).  A frame given to a component is
    /// held by none of the component's (E109), so these are its body's own relations.
    fn joint(&self, r: &Ref, found: &mut Vec<usize>) {
        let name = r.root.text.as_str();
        let Some(&frame) = self.at.get(name) else { return };
        if !matches!(&self.body[frame].kind, StmtKind::Decl(d) if d.kind == EntKind::Frame) {
            return;
        }
        found.push(frame);
        for (j, st) in self.body.iter().enumerate() {
            let StmtKind::Relation(rel) = &st.kind else { continue };
            let Some(w) = rel.form.written() else { continue };
            if w.ops.iter().any(|o| o.root.text == name) {
                found.extend(w.ops.iter().filter_map(|o| self.at.get(o.root.text.as_str())));
                found.push(j);
            }
        }
    }

    fn component(&self, inst: &Instance, module: Option<usize>) -> Option<&'a Component> {
        let i = self.walk.prog.resolve_component(&inst.component.text, module).ok()?;
        Some(&self.walk.prog.components[i])
    }

    /// Whether `path` past an instance of `comp` names a set: the instance itself, of a family of
    /// them, or one its body makes.
    fn makes(&self, comp: &Component, path: &[Seg]) -> bool {
        let Some((Seg::Field(f), rest)) = path.split_first() else { return comp.set.is_some() };
        if comp.set.is_some() && rest.is_empty() && f.text == crate::syntax::Member::Surface.word() {
            return true; // its boundary
        }
        comp.body.iter().any(|st| match &st.kind {
            StmtKind::Set(s) => s.name.text == f.text,
            StmtKind::Instance(inst) if inst.name.text == f.text => {
                self.component(inst, comp.module).is_some_and(|c| self.makes(c, rest))
            }
            _ => false,
        })
    }
}
