//! **A corner between elements declared apart** (#35, Solvent §6.6): `l1 -> l2`, both named, means
//! what `(l1 := line) -> (l2 := line)` does — the two share one point, by aliasing and never by a
//! row.  A chain that declares its links threads them as it is parsed (`parser::chains::thread`);
//! here the declarations stand anywhere in the body, so the same rule is applied to them once the
//! walk has them all: the slot of one side takes the name of the other's boundary.

use super::*;
use crate::constraints::{tangency_at, Touch};
use crate::model::EntKind;
use crate::syntax::{Arg, Chained, Fall, OpArg, RelationForm, Seg, MARKER};

/// One side of a corner as its declaration has it: where that stands in the walk's output, its
/// kind, and the end the chain passes through.
struct Side {
    at: usize,
    kind: EntKind,
    slot: usize,
}

/// Whether a statement is a worded joint that threads (`-> tangent`).
fn threaded(c: Chained) -> bool {
    matches!(c, Chained::Joint | Chained::Close
        | Chained::Member { fall: Fall::Joint | Fall::Close, .. })
}

impl Walk<'_> {
    /// Every corner between two named elements threaded, in statement order, as a chain threads
    /// its own (#35), and each `-> tangent` between two named elements given the regular form at
    /// the end it stands at.  Read before any reference is resolved, so `l2.p1` names the shared
    /// point wherever it is written.
    pub(super) fn threads(&mut self, alias: &BTreeMap<String, String>) {
        let marked = |st: &Stmt| match &st.kind {
            StmtKind::Relation(r) => r.form.written().is_some_and(|w| w.word.text == MARKER),
            _ => false,
        };
        if !self.out.iter().any(|(st, ..)| marked(st)) {
            return;
        }
        // where each line and arc the walk made is declared, by its absolute name
        let decls: BTreeMap<String, usize> = self.out.iter().enumerate()
            .filter_map(|(i, (st, ..))| match &st.kind {
                StmtKind::Decl(d) => Some((d.name.key().text.clone(), i)),
                _ => None,
            }).collect();
        // the ends each corner met at, for the words standing on it: by its two operands
        let mut met: Vec<(usize, usize, Touch, Touch)> = Vec::new();
        for i in 0..self.out.len() {
            let (st, _, sc) = &self.out[i];
            let StmtKind::Relation(r) = &st.kind else { continue };
            let Some(w) = r.form.written() else { continue };
            // a corner's two, and then the links of the chain it stands in
            let [a, b, run @ ..] = &w.ops[..] else { continue };
            let word = w.word.text.clone();
            let corner = word == MARKER;
            if !corner && !(word == "tangent" && w.args.is_empty() && threaded(st.chained)) {
                continue;
            }
            let (a, b, sc, span) = (a.clone(), b.clone(), sc.clone(), w.word.span);
            let place = |r: &Ref| self.absolute_in(r, &sc, alias)
                .and_then(|abs| decls.get(&abs).copied());
            if corner {
                let run: Vec<Option<usize>> = run.iter().map(&place).collect();
                match (place(&a), place(&b)) {
                    (Some(x), Some(y)) => match self.corner(alias, &decls, &run, (&a, x), (&b, y), &sc) {
                        Ok((p, q)) => met.push((x, y, p, q)),
                        Err(message) => self.err(Code::E040, span, message),
                    },
                    (x, _) => {
                        let r = if x.is_none() { &a } else { &b };
                        self.err(Code::E101, r.span, format!(
                            "`{}` is no line or arc declared here, and `->` joins two that are: \
                             name the point where they meet, or say the two points `coincident`",
                            crate::syntax::ref_text(r)));
                    }
                }
                continue;
            }
            let (Some(x), Some(y)) = (place(&a), place(&b)) else { continue };
            let Some(&(.., p, q)) = met.iter().rev().find(|m| (m.0, m.1) == (x, y)) else {
                continue;
            };
            let Some(t) = tangency_at(p, q) else {
                self.err(Code::E040, span, "`tangent` does not join an arc to an arc at a corner: \
                    they already meet there, and there is no regular form left to state".to_string());
                continue;
            };
            let StmtKind::Relation(r) = &mut self.out[i].0.kind else { continue };
            let RelationForm::Written(w) = &mut r.form else { continue };
            w.word.text = t.word.to_string();
            if t.swap {
                w.ops.swap(0, 1);
            }
            w.args.extend(t.at.map(|end| OpArg::Named(
                Name { text: "at".into(), span }, Arg::Word(end.to_string()))));
        }
        self.out.retain(|(st, ..)| !marked(st));
    }

    /// The absolute name of what `r` denotes, where it is a whole entity's.
    fn absolute_in(&self, r: &Ref, sc: &Scope, alias: &BTreeMap<String, String>) -> Option<String> {
        let solids = BTreeSet::new();
        Lookup { names: &self.names, solids: &solids, alias, units: self.units,
                 standard: &self.standard }
            .find(r, sc)
            .and_then(|(abs, rest)| rest.is_empty().then_some(abs))
    }

    /// The name declaration `i` gives its boundary point `slot`, where it gives one.
    fn end_named(&self, i: usize, slot: usize) -> Option<Ref> {
        let StmtKind::Decl(d) = &self.out[i].0.kind else { return None };
        d.children.get(slot)?.first()?.as_ref().cloned()
    }

    /// The point standing at `slot` of declaration `i`, whichever of its names it is written by:
    /// `b` and `l1.p2` are one point where `l1 := line(a, b)`, and a slot nobody names is its own
    /// dotted name.
    fn end_at(&self, alias: &BTreeMap<String, String>, decls: &BTreeMap<String, usize>,
              i: usize, slot: usize) -> Option<(String, Vec<String>)> {
        let (mut i, mut slot) = (i, slot);
        for _ in 0..MAX_DEPTH {
            let StmtKind::Decl(d) = &self.out[i].0.kind else { return None };
            let Some(r) = self.end_named(i, slot) else {
                return Some((d.name.key().text.clone(), vec![d.kind.end_name(slot)?.to_string()]));
            };
            let solids = BTreeSet::new();
            let (abs, rest) = Lookup { names: &self.names, solids: &solids, alias,
                units: self.units, standard: &self.standard }.find(&r, &self.out[i].2)?;
            // another element's own boundary, which its declaration may name in turn
            let next = match &rest[..] {
                [field] => decls.get(&abs).and_then(|&j| {
                    let StmtKind::Decl(d) = &self.out[j].0.kind else { return None };
                    let e = d.kind.ends()?;
                    [e.entry, e.exit].into_iter()
                        .find(|&s| d.kind.end_name(s) == Some(field.as_str())).map(|s| (j, s))
                }),
                _ => None,
            };
            match next {
                Some(at) => (i, slot) = at,
                None => return Some((abs, rest)),
            }
        }
        None
    }

    /// Which of a run's arcs the chain walks from their end (#528), read off the declarations by
    /// `parser::chains::walks`' rule: both ends named, and the neighbour met at the other one.
    fn walked_back(&self, alias: &BTreeMap<String, String>, decls: &BTreeMap<String, usize>,
                   run: &[Option<usize>]) -> BTreeSet<usize> {
        let ends = |i: usize, back: bool| {
            let StmtKind::Decl(d) = &self.out[i].0.kind else { return None };
            d.kind.ends().map(|e| if back { (e.exit, e.entry) } else { (e.entry, e.exit) })
        };
        let both = |i: usize| {
            let StmtKind::Decl(d) = &self.out[i].0.kind else { return false };
            d.kind == EntKind::Arc && ends(i, false).is_some_and(|(s, e)| {
                self.end_named(i, s).is_some() && self.end_named(i, e).is_some()
            })
        };
        let entered = |i, back| ends(i, back).and_then(|(s, _)| self.end_at(alias, decls, i, s));
        let left = |i, back| ends(i, back).and_then(|(_, e)| self.end_at(alias, decls, i, e));
        let mut back = BTreeSet::new();
        // one arc's direction may say its neighbour's; each is turned once, so this ends
        loop {
            let mut turned = false;
            for w in run.windows(2) {
                let [Some(l), Some(r)] = *w else { continue };
                let (p, q) = (left(l, back.contains(&l)), entered(r, back.contains(&r)));
                if p.is_none() || q.is_none() || p == q {
                    continue;
                }
                if !back.contains(&r) && both(r) && entered(r, true) == p {
                    turned = back.insert(r);
                } else if !back.contains(&l) && both(l) && left(l, true) == q {
                    turned = back.insert(l);
                }
            }
            if !turned {
                return back;
            }
        }
    }

    /// `a -> b` threaded: `a` left where the chain leaves it and `b` entered where it comes in, an
    /// arc of the `run` walked from its end the other way round (`walked_back`).  One name fills the other
    /// side's slot; two must be one point; and with none, the side built first keeps its own and
    /// the other takes its dotted name (`parser::chains::thread`'s rule).
    fn corner(
        &mut self,
        alias: &BTreeMap<String, String>,
        decls: &BTreeMap<String, usize>,
        run: &[Option<usize>],
        (a, x): (&Ref, usize),
        (b, y): (&Ref, usize),
        sc: &Scope,
    ) -> Result<(Touch, Touch), String> {
        use crate::syntax::ref_text;
        if x == y {
            return Err(format!("`{}` meets itself at no corner", ref_text(a)));
        }
        let kind = |i: usize, r: &Ref| {
            let StmtKind::Decl(d) = &self.out[i].0.kind else { unreachable!("a declaration") };
            d.kind.ends().map(|e| (d.kind, e)).ok_or_else(|| format!(
                "a corner joins lines and arcs; {} `{}` has no ends to thread", d.kind.a(),
                ref_text(r)))
        };
        let ((ka, ea), (kb, eb)) = (kind(x, a)?, kind(y, b)?);
        let named = |i: usize, slot: usize| self.end_named(i, slot);
        // what a name denotes, read where its declaration writes it
        let point = |i: usize, r: &Ref| {
            let solids = BTreeSet::new();
            Lookup { names: &self.names, solids: &solids, alias, units: self.units,
                     standard: &self.standard }.find(r, &self.out[i].2)
        };
        let back = self.walked_back(alias, decls, run);
        let left = Side { at: x, kind: ka, slot: if back.contains(&x) { ea.entry } else { ea.exit } };
        let right =
            Side { at: y, kind: kb, slot: if back.contains(&y) { eb.exit } else { eb.entry } };
        let shared = |s: &Side| self.end_at(alias, decls, s.at, s.slot);
        // one point already, whichever of its names each writes: nothing to fill
        if shared(&left).is_none() || shared(&left) != shared(&right) {
            // the dotted name of a side's own boundary, as the corner's statement names the side
            let own = |r: &Ref, s: &Side| {
                let mut r = r.clone();
                let field = s.kind.end_name(s.slot).unwrap_or("end");
                r.path.push(Seg::Field(Name::new(field)));
                r
            };
            let (from, into, r) = match (named(x, left.slot), named(y, right.slot)) {
                (Some(p), Some(q)) => return Err(format!(
                    "the joint names two points: `{}` leaves at `{}` and `{}` arrives at `{}`",
                    ref_text(a), ref_text(&p), ref_text(b), ref_text(&q))),
                (Some(p), None) => (x, &right, p),
                (None, Some(q)) => (y, &left, q),
                (None, None) => {
                    let rank = |s: &Side| (build_rank(s.kind), s.at);
                    match rank(&left) < rank(&right) {
                        true => (x, &right, own(a, &left)),
                        false => (y, &left, own(b, &right)),
                    }
                }
            };
            // the name is read where the filled declaration stands, and must say there what it
            // says where it was written
            let minted = named(x, left.slot).is_none() && named(y, right.slot).is_none();
            let here = Lookup { names: &self.names, solids: &BTreeSet::new(), alias,
                                units: self.units, standard: &self.standard }.find(&r, sc);
            let written = if minted { here } else { point(from, &r) };
            if written.is_none() || point(into.at, &r) != written {
                return Err(format!(
                    "`{}` and `{}` are not declared in one body, and `->` shares a point between \
                     elements that are: say the two points `coincident`", ref_text(a),
                    ref_text(b)));
            }
            let (at, slot) = (into.at, into.slot);
            if let StmtKind::Decl(d) = &mut self.out[at].0.kind {
                if d.children.len() <= slot {
                    d.children.resize(slot + 1, Vec::new());
                }
                d.children[slot] = vec![Kid::Ref(r)];
            }
        }
        let touch = |s: &Side| Touch { kind: Some(s.kind), end: Some(s.slot) };
        Ok((touch(&left), touch(&right)))
    }
}
