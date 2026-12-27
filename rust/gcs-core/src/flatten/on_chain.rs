//! **A chain read at a place of it** (#880): a named chain of lines and arcs, `route := bend ->
//! tangent line(k1, k2)`, is a path whose number runs from 0 to how many links it has, link `k`
//! while it is in `(k, k + 1)` and the fraction of that link past `k` — as a face family runs over
//! one (`Walk::walk_legs`) and `gcs_solve::path::Path::Chain` reads one.  So what is said of a
//! chain at a place of it is said of the link that place is on: a contact pinned there, `m
//! coincident(t == 1.5) route`, is one with the second link half way along it, and a tangent, a
//! centre of curvature or a step from a point so held (`route tangent(at: m) l`, `hint(at: m,
//! along: route)`) is that link's there.  Lowered once every name is absolute, so the elaborator
//! reads no chain as a curve: the one statement left naming the chain is the joint held along the
//! whole of it (`g coincident f.axis`), a motion's and no row (`program::motions`).
//!
//! A chain enters a line at its `p1` (`parser::chains::thread`), so the place on it is its own; an
//! arc walked from its end already runs from there (`Sketch::arc_runs_back`).
use super::Walk;
use crate::ir::{Operation, Statement};
use crate::program::{public_path, Code};
use crate::syntax::{num, ref_text, Arg, OpArg, Ref, Written};
use std::collections::BTreeMap;

impl Walk<'_> {
    pub(super) fn on_chains(&mut self, flat: &mut Vec<Statement>) {
        // each named chain's links as the walk left them, absolute, in the order it is run: a
        // link inside an instance is one name, `r.k1`, and no part `k1` of an entity `r`
        let chains: BTreeMap<String, Vec<Ref>> = flat.iter().filter_map(|st| match &st.kind {
            Operation::Chain(c) => {
                Some((c.name.key().text.clone(), c.links.clone()))
            }
            _ => None,
        }).collect();
        if chains.is_empty() {
            return;
        }
        // the points held at a place of a chain, by the two names: the link each is on
        let mut held: BTreeMap<(String, String), Ref> = BTreeMap::new();
        for st in flat.iter_mut() {
            let Operation::Relation(r) = &mut st.kind else { continue };
            let claim = r.claim;
            let crate::syntax::RelationForm::Written(w) = &mut r.form else { continue };
            let Some(c) = operand(w, &chains).filter(|_| w.word.text == "coincident") else {
                continue;
            };
            let Some(OpArg::Slot { arg, .. }) = w.args.iter_mut()
                .find(|a| matches!(a, OpArg::Slot { key, .. } if key.text == "t")) else { continue };
            let Arg::Seed { value, pinned: true, dim } = arg else { continue };
            let (chain, n) = (ref_text(&w.ops[c]), chains[&ref_text(&w.ops[c])].len());
            // one with a unit is no place on a link either, and is said where the link reads it
            if dim.is_scalar() && !(0.0..=n as f64).contains(value) {
                let m = format!("`{}` has {n} links, so a place on it is within (0, {n}), link `k` \
                                 while it is in (k, k + 1), and {} is past it", public_path(&chain),
                                num(*value));
                self.err(Code::E080, w.word.span, m);
                continue;
            }
            let k = (value.floor() as usize).min(n - 1);
            let link = chains[&chain][k].clone();
            *value -= k as f64;
            if !claim {
                held.insert((ref_text(&w.ops[1 - c]), chain), link.clone());
            }
            rename(&mut w.ops[c], &link);
        }
        flat.retain_mut(|st| {
            match &mut st.kind {
                Operation::Relation(r) => {
                    let crate::syntax::RelationForm::Written(w) = &mut r.form else {
                        return true;
                    };
                    let Some(c) = operand(w, &chains) else { return true };
                    // a line of it has none, and at a joint it jumps
                    if w.word.text == "curvature" {
                        let m = format!("`{}` is a chain of lines and arcs, with no centre of \
                                         curvature to run along it: a frame along it is the \
                                         rotation-minimising one, `std.stations.Along(g, up: …)`",
                                        public_path(&ref_text(&w.ops[c])));
                        self.err(Code::E080, w.ops[c].span, m);
                        return false;
                    }
                    let at = w.args.iter().find_map(|a| match a {
                        OpArg::Named(k, Arg::Ref(p)) if k.text == "at" => Some(ref_text(p)),
                        _ => None,
                    });
                    let on = at.and_then(|p| held.get(&(p, ref_text(&w.ops[c]))));
                    if let Some(link) = on {
                        rename(&mut w.ops[c], link);
                    }
                }
                Operation::Decl(d) => {
                    let Some(at) = d.seed_at.as_mut() else { return true };
                    let Some(along) = at.along.as_mut() else { return true };
                    if let Some(link) = held.get(&(ref_text(&at.what), ref_text(along))) {
                        rename(along, link);
                    }
                }
                _ => {}
            }
            true
        });
    }
}

/// Which of a relation's two operands names a chain.
fn operand(w: &Written, chains: &BTreeMap<String, Vec<Ref>>) -> Option<usize> {
    if w.ops.len() != 2 {
        return None;
    }
    w.ops.iter().position(|r| chains.contains_key(&ref_text(r)))
}

fn rename(r: &mut Ref, to: &Ref) {
    *r = Ref { span: r.span, ..to.clone() };
}
