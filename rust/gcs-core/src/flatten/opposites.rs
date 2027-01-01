//! **An axis or a line turned round** (#1897), `-std.x`: the opposite of the axis or the line it is
//! written before, wherever one is named — an operand, a selector (`along: -std.x`), a call's or a
//! word's argument, a direction, and a definition, `aft := -std.x`, which names it.
//!
//! It is one rule, at one place in the reading of a reference (`Turned`, asked by
//! `resolve::rewrite` of every reference there is).  The parser reads the sign as the last step of
//! the reference's path (`Seg::Opposite`), so a name given to an opposite, and a sign before that
//! name, come to a path as any other name does; the signs in it are counted here, two being none,
//! and one before what has no direction is refused.
//!
//! What it stands for is the axis or the line there is, **read the other way**: an axis whose
//! direction is that one's negated and whose place is its own, a line over the same two points from
//! its end to its start.  It is worked out from the one it is of (`model::Mirror::opposite`), as a
//! mirrored instance's image is, so it adds no unknown and no equation and is never drawn; one is
//! made however many times the drawing reads it (`Opposite`, which the elaborator builds).
//!
//! **What is a number and what is an axis.**  `-w` is a number wherever a number answers to it, as
//! it was before an axis could be written so.  A call's argument is what its formal's type says
//! (`given`); a definition, a group's member and a list's item, which have none, are a number where
//! they come to one and an opposite where what they name is drawn.

use super::keys;
use crate::model::EntKind;
use crate::program::Code;
use crate::syntax::{self, ref_text, Block, InstVal, Instance, Name, Program, Ref, Seg, Span, Ty,
                    OPPOSITE};
use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};

/// One axis or line the drawing reads turned round: what it is of, by its absolute name, as what,
/// and where it is first read so.
#[derive(Clone, Debug)]
pub struct Opposite {
    pub of: Ref,
    pub kind: EntKind,
    pub span: Span,
}

/// `text`, written at the end of `at` (past its label, where it has one), where it is a reference
/// turned round (`-std.x`): `None` for a name, and for anything else a number may be.
pub(crate) fn signed(text: &str, at: Span) -> Option<Ref> {
    let from = (at.hi as usize).saturating_sub(text.len());
    let text = crate::expr::bare(text);
    if !text.starts_with('-') {
        return None;
    }
    syntax::reference_at(&text, from)
}

impl InstVal {
    /// What an argument or a member names, one turned round among them: `None` for a number.
    pub(crate) fn names(&self, at: Span) -> Option<std::borrow::Cow<'_, Ref>> {
        match self {
            InstVal::Ref(r) => Some(std::borrow::Cow::Borrowed(r)),
            InstVal::Expr(t) => signed(t, at).map(std::borrow::Cow::Owned),
            _ => None,
        }
    }
}

/// `p` with each argument that is an axis or a line turned round read as the reference it is,
/// where its formal takes what is drawn, and each item of a list written in place — `None` where
/// there is none.  The parser, which knows no formal's type, keeps `-w` as the text of a number.
pub(crate) fn given(p: &Program) -> Option<Program> {
    let texts = std::iter::once(p.text()).chain(p.modules.iter().map(|m| m.text.as_str()));
    if !texts.into_iter().any(written) {
        return None;
    }
    let mut q = p.clone();
    let mut any = false;
    let root = q.components.len().saturating_sub(1);
    for (k, c) in q.components.iter_mut().enumerate() {
        let file = if k == root { None } else { c.module };
        any |= read(p, c, file);
    }
    for (k, m) in q.modules.iter_mut().enumerate() {
        any |= read(p, &mut m.root, Some(k));
    }
    for w in &mut q.words {
        let file = w.module;
        any |= read(p, w, file);
    }
    any.then_some(q)
}

/// Whether `text` may write an argument or an item turned round: a sign after what one follows,
/// before a name.
fn written(text: &str) -> bool {
    let b = text.as_bytes();
    let past = |mut i: usize, on: &[u8]| {
        while b.get(i).is_some_and(|c| on.contains(c)) {
            i += 1;
        }
        b.get(i).copied()
    };
    let before = |i: usize| b[..i].iter().rev().copied().find(|c| !c.is_ascii_whitespace());
    text.match_indices('-').any(|(i, _)| {
        matches!(before(i), Some(b':' | b'(' | b',' | b'['))
            && past(i + 1, b" \t-(").is_some_and(|c| c.is_ascii_alphabetic() || c == b'_' || c > 127)
    })
}

/// `given` of the calls and the lists in `x`, written in `file`: whether there was any.
fn read(p: &Program, x: &mut (impl crate::archive::Wire + 'static), file: Option<usize>) -> bool {
    let mut any = false;
    x.each(&mut |it: &mut dyn std::any::Any| {
        if let Some(i) = it.downcast_mut::<Instance>() {
            let Ok(k) = p.resolve_component(&i.component.text, file) else { return };
            let comp = &p.components[k];
            let drawn: Vec<bool> = super::bindings::formals_of(comp, i).into_iter()
                .map(|(f, _)| f.is_some_and(|f| matches!(f.ty, Ty::Ent(_) | Ty::Path))).collect();
            for (a, _) in i.args.iter_mut().zip(drawn).filter(|(_, drawn)| *drawn) {
                any |= named(&mut a.value, a.span);
            }
        } else if let Some(b) = it.downcast_mut::<Block>() {
            for a in b.items.iter_mut().flat_map(|i| &mut i.list) {
                any |= named(&mut a.value, a.span);
            }
        }
    });
    any
}

/// `v` as the reference turned round it is, where it is one.
fn named(v: &mut InstVal, at: Span) -> bool {
    let InstVal::Expr(t) = v else { return false };
    let Some(r) = signed(t, at) else { return false };
    *v = InstVal::Ref(r);
    true
}

/// The signs `rest`, the path past a name, is read with: whether they come to one, and what is read
/// past them (`aft.p1`, `aft` a line turned round) — each taken from `rest`, which is left as the
/// path of what is turned.  `None` where it has none.
pub(super) fn signs(rest: &mut Vec<String>) -> Option<(bool, Vec<String>)> {
    let last = rest.iter().rposition(|s| s == OPPOSITE)?;
    let past = rest.split_off(last + 1);
    let all = rest.len();
    rest.retain(|s| s != OPPOSITE);
    Some(((all - rest.len()) % 2 == 1, past))
}

/// What turns a reference round: every axis and line declared, by its kind, and each opposite a
/// statement read.
pub(super) struct Turned<'t> {
    pub directions: &'t BTreeMap<String, EntKind>,
    pub read: &'t RefCell<BTreeMap<String, Opposite>>,
    /// What was refused where a name was given to it turned round (`Walk::turned_names`).
    pub said: &'t BTreeSet<String>,
}

impl Turned<'_> {
    /// `r`, resolved to what is declared as `abs` and what `rest` names past it, read the other
    /// way where `odd`, and `past` read of that — or, where that is neither an axis nor a line,
    /// what is said of it, `written` as it is: nothing where it is read by a name given to it
    /// turned round, which was said there.
    pub fn round(&self, r: &mut Ref, abs: &str, rest: &[String], (odd, past): (bool, Vec<String>),
                 written: &str) -> Result<(), Option<(Code, String)>> {
        let field = |f: &String| Seg::Field(Name::new(f.as_str()));
        if !odd {
            r.path.extend(past.iter().map(field));
            return Ok(());
        }
        let Some(kind) = self.direction(abs, rest) else {
            let named = !written.starts_with('-') && self.said.contains(&path(abs, rest));
            return Err((!named).then(|| undirected(written)));
        };
        // a line a mirrored instance's body drew is turned round there, and that imaged with the
        // rest of the body; an axis's image is turned round where it is read
        let imaged = kind == EntKind::Line && r.root.text != abs;
        let of = if imaged { Ref { root: Name { text: abs.to_string(), ..r.root.clone() },
                                   ..r.clone() } } else { r.clone() };
        let key = keys::opposite(&ref_text(&of));
        self.read.borrow_mut().entry(key.clone())
            .or_insert(Opposite { of, kind, span: r.span });
        r.root.text = if imaged { keys::image(&key) } else { key };
        r.path = past.iter().map(field).collect();
        Ok(())
    }

    /// Whether what `rest` names past `abs` is an axis or a line, and which.
    fn direction(&self, abs: &str, rest: &[String]) -> Option<EntKind> {
        match rest.last().map(String::as_str) {
            Some("u" | "v" | "axis" | crate::program::NORMAL) => Some(EntKind::Axis),
            Some(_) => None,
            None => self.directions.get(abs).copied()
                .or_else(|| keys::datum_axis(abs).then_some(EntKind::Axis)),
        }
    }
}

impl super::Walk<'_> {
    /// **`abs`, a definition or a group's member that comes to no number and is written as what is
    /// drawn turned round** (`aft := -std.x`): an alias of that, as a member naming geometry is —
    /// `false` where `text` is written as anything else.  What `said` found wrong of it as a number
    /// is kept, for where it names nothing (`turned_names`).
    pub(super) fn turned_name(&mut self, abs: String, text: &str, scope: &super::Scope,
                              said: crate::program::Diag) -> bool {
        let Some(r) = signed(text, said.span).filter(Ref::is_opposite) else { return false };
        let at = self.written_in(&r, scope);
        self.aliases.push((abs.clone(), r.clone(), at.clone()));
        self.checks.turned.push((abs, r, at, said));
        true
    }

    /// `turned_name` in the body a curve is compiled from, where every text that comes to no value
    /// is kept (`keep_text`): beside it, unless what it is of is one of those.
    pub(super) fn turned_in_curve(&mut self, abs: &str, text: &str, at: Span,
                                  scope: &super::Scope) {
        if self.sym.is_none() {
            return;
        }
        let r = signed(text, at).filter(Ref::is_opposite);
        if let Some(r) = r.filter(|r| self.kept(&ref_text(&r.clone().opposite()), scope).is_none()) {
            let at = self.written_in(&r, scope);
            self.aliases.push((abs.to_string(), r, at));
        }
    }

    /// **Every name given to what is turned round, judged once every name is known** — a definition,
    /// a group's member, a call's argument, a list's item: of what has no direction, as a sign
    /// before it is anywhere, once, where it is written and quiet where it is read (`Turned::said`);
    /// and a definition of nothing, as it was found wrong.  What was refused so.
    pub(super) fn turned_names(&mut self, alias: &BTreeMap<String, String>) -> BTreeSet<String> {
        let mut refused = BTreeSet::new();
        for (_, r, sc) in self.aliases.clone() {
            if !r.is_opposite() {
                continue;
            }
            let Some((to, mut rest)) = self.look(alias).find(&r, &sc) else { continue };
            signs(&mut rest);
            // (what no declaration of the walk tells the kind of is judged where it is read)
            let direction = match self.part_kind(&to, &rest) {
                Some(k) => matches!(k, EntKind::Axis | EntKind::Line),
                None => !self.sets.made.contains_key(&to),
            };
            if !direction {
                let (code, why) = undirected(&ref_text(&r));
                self.once(code, r.span, why);
                refused.insert(path(&to, &rest));
            }
        }
        for (abs, r, sc, said) in std::mem::take(&mut self.checks.turned) {
            if self.look(alias).find(&r, &sc).is_none() {
                self.once(said.code, said.span, said.message);
                self.checks.unworked.insert(abs);
            }
        }
        refused
    }
}

/// What `rest` names past `abs`, as one text.
fn path(abs: &str, rest: &[String]) -> String {
    std::iter::once(abs).chain(rest.iter().map(String::as_str)).collect::<Vec<_>>().join(".")
}

/// What a sign before `written` is told where that has no direction to turn.
pub(super) fn undirected(written: &str) -> (Code, String) {
    let of = written.trim_start_matches(['-', '(', ' ']);
    (Code::E040, format!("`{written}` turns `{of}` round, which is neither an axis nor a line: a \
        sign before a name is that axis or that line the other way along itself, `-std.x`"))
}

impl super::Expansion {
    /// The lines a curve's body reads turned round, declared with the rest of it as what they are:
    /// a body lowered for a curve is lines over its points, and knows no other way about
    /// (`program::curves`, `program::traced`).
    pub(super) fn declare_opposites(&mut self) {
        for (n, (key, o)) in self.opposites.iter().enumerate() {
            if o.kind != EntKind::Line {
                continue;
            }
            let end = |p: &str| {
                let mut r = o.of.clone();
                r.path.push(Seg::Field(Name::new(p)));
                vec![syntax::Kid::Ref(r)]
            };
            let name = syntax::DeclName::Written(Name { text: key.clone(), span: o.span });
            let d = syntax::Decl {
                kind: EntKind::Line,
                children: vec![end("p2"), end("p1")],
                seed: Vec::new(),
                seed_text: Vec::new(),
                ..syntax::Decl::point(name, [0.0; 2], None)
            };
            // (an identity no statement of the body has)
            let st = syntax::Stmt { id: syntax::StmtId(u32::MAX - n as u32), span: o.span,
                                    kind: syntax::StmtKind::Decl(d), chained: Default::default() };
            if let Ok(st) = crate::ir::Statement::lower(st, Vec::new()) {
                self.flat.push(st);
            }
        }
    }
}
