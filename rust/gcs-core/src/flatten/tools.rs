//! **A set a body is cut by, joined to or kept in common with** ([0.412]): the term a body word
//! states (`x cut B := B and { p | p not in x }`) is over solids where the body is built, and `x`
//! is any set of points.  A solid is one; a set the document names (`rod := { p | … }`, `hole :=
//! Through(bore)`) or writes in place is made one here, `solid(x)` hidden beside it, by the walk
//! that makes any solid of a set, so a set that says a sweep is that sweep and any other a region.
//! One set is one solid however many bodies it is a term of.
//!
//! Its name is the set's (`keys::tool`, which `vocab::public_path` leaves out), so a face it puts
//! in a body is called by the set: `plate.hole.bore`.  A set written in place has no name, and
//! neither has a face of it: a report calls one a face of the body.
use super::{apply::local, keys, Scope, Walk};
use crate::syntax::{BodyWord, Chained, Cmp, Decl, DeclName, Kid, Name, Ref, SolidRel, Stmt, StmtKind, Sweep};

impl Walk<'_> {
    /// Each body term over a set (`StmtKind::SolidRel`) made one over the solid of that set, made
    /// where the walk has none yet.  Whether any was made.
    pub(super) fn tools(&mut self) -> bool {
        if self.sets.made.is_empty() {
            return false;
        }
        self.taken_apart();
        let alias = super::resolve::Lazy::new(self);
        let access = self.access_now(&alias);
        let mut found: Vec<(usize, String)> = self.out.iter().enumerate().filter_map(|(i, (st, _, sc))| {
            let StmtKind::SolidRel(r) = &st.kind else { return None };
            if self.reads_past(&st.kind, sc, &access, &alias) {
                return None;
            }
            let (abs, rest) = self.look(&alias).raw(&r.what, sc)?;
            (rest.is_empty() && self.sets.made.contains_key(&abs)).then_some((i, abs))
        }).collect();
        drop(alias);
        let mut made = false;
        // (a set in union with a body must have an end, so its solid is made, and refused, there)
        let united = |&(i, _): &(usize, String)| {
            !matches!(&self.out[i].0.kind, StmtKind::SolidRel(r) if r.word == BodyWord::Union)
        };
        found.sort_by_key(united);
        for (i, abs) in found {
            let solid = keys::tool(&abs);
            if !self.names.contains(&solid) {
                self.tool_of(i, &abs);
                made = true;
            }
            let StmtKind::SolidRel(r) = &mut self.out[i].0.kind else { unreachable!("found above") };
            r.what = local(solid.clone(), r.what.span);
            self.named_from(i, &solid);
        }
        made
    }

    /// **A set kept in common with a body, that is outside solids** (`B and { p | p not in a; p
    /// not in b; … }`): what is within several statements is within each, so each membership out of
    /// a solid is that solid cut from the body, a term of its own, and the rest of the statements
    /// are the set kept in common, if any are left — a set outside solids alone being no solid.
    /// Such a one has no end, and no body it is joined to ends it: in `union` it is refused.
    fn taken_apart(&mut self) {
        for i in 0..self.out.len() {
            let (st, path, sc) = &self.out[i];
            let StmtKind::SolidRel(r) = &st.kind else { continue };
            if r.word == BodyWord::Cut {
                continue;
            }
            let alias = super::resolve::Lazy::new(self);
            let found = |r: &Ref, sc: &Scope| {
                self.look(&alias).raw(r, sc).filter(|(_, rest)| rest.is_empty()).map(|(abs, _)| abs)
            };
            let (Some(set), Some(body)) = (found(&r.what, sc), found(&r.body, sc)) else { continue };
            let Some(site) = self.sets.made.get(&set) else { continue };
            let lit = site.lit();
            // the solids it is outside of, by the statement saying so
            let out: Vec<(usize, String)> = lit.body.iter().enumerate().filter_map(|(k, st)| {
                let StmtKind::Relation(rel) = &st.kind else { return None };
                let w = rel.form.written().filter(|w| {
                    matches!(w.side(), Some((Cmp::Ge, None))) && w.grow().is_none()
                })?;
                let [p, x] = &w.ops[..] else { return None };
                let own = p.path.is_empty() && p.root.text == lit.bound.text;
                let x = found(x, site.scope()).filter(|_| own)?;
                self.solid_names.contains(&x).then_some((k, x))
            }).collect();
            if out.is_empty() {
                continue;
            }
            let rest = keys::rest(&set);
            let left = site.without(|k| out.iter().any(|(j, _)| *j == k));
            if r.word == BodyWord::Union {
                if left.is_none() {
                    let why = crate::solid::region::no_end(&crate::vocab::public_path(&set));
                    let at = st.span;
                    drop(alias);
                    self.once(crate::program::Code::E080, at, why);
                }
                continue;
            }
            let mut terms: Vec<SolidRel> = out.iter().map(|(_, x)| SolidRel {
                word: BodyWord::Cut, what: local(x, r.what.span), body: local(&body, r.body.span),
                span: r.span,
            }).collect();
            if left.is_some() {
                terms.push(SolidRel { word: BodyWord::Common, what: local(&rest, r.what.span),
                                      body: local(&body, r.body.span), span: r.span });
            }
            let mut stated: Vec<_> = terms.into_iter().map(|r| {
                let st = Stmt { kind: StmtKind::SolidRel(r), ..st.clone() };
                (st, path.clone(), Scope::absolute())
            }).collect();
            drop(alias);
            if let Some(left) = left {
                self.names.insert(rest.clone());
                self.sets.made.entry(rest).or_insert(left);
            }
            self.out[i] = stated.pop().expect("a term at least");
            self.out.extend(stated);
        }
    }

    /// The solid of the set `abs`, for the term at `i`: `solid(S)` walked where the set's words
    /// are read — the call's for a family's instance that says a sweep, the literal's own for one
    /// written by hand — at the statement that states the term.
    fn tool_of(&mut self, i: usize, abs: &str) {
        let (st, path, _) = &self.out[i];
        let StmtKind::SolidRel(r) = &st.kind else { unreachable!("a body's term") };
        let (at, path) = (r.what.span, path.clone());
        let (id, span) = (st.id, st.span);
        // where its name is read bare: a prefix of it, else the root
        let scope = [self.said.get(abs).map(|(_, sc)| sc), Some(self.sets.made[abs].scope())]
            .into_iter().flatten().find(|sc| abs.starts_with(sc.prefix())).cloned()
            .unwrap_or_else(Scope::absolute);
        let here = abs[scope.prefix().len()..].to_string();
        let name = DeclName::Key(Name { text: keys::tool(&here), span: crate::syntax::Span::at(at.lo as usize) });
        let mut d = Decl::point(name, [0.0; 2], None);
        d.kind = crate::model::EntKind::Solid;
        (d.seed, d.seed_text) = (Vec::new(), Vec::new());
        // (scaffolding, whether or not it stands: never a part of its own)
        d.annotations.roles.construction = true;
        d.children = vec![vec![Kid::Ref(local(here, at))]];
        d.sweep = Some(Sweep::Body);
        let made = Stmt { id, kind: StmtKind::Decl(d), span, chained: Chained::No };
        let mut vals = (*scope.vals).clone();
        self.body(&[made], &scope, &mut vals, &path, 1);
    }
}
