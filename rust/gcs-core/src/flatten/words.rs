//! **Relation words** (§9.9): a statement written with a word a file defines is that word's body
//! **applied** (#103, `flatten::apply`): its operands are the word's bound variables, each an
//! alias of what the statement wrote; its parameters, given by label, are numbers bound in the
//! body's scope, selector words put where the body's words stand, or entities, each an alias of
//! the reference given as an operand is (`n square(up: std.z) g`, #250); and the body is closed
//! over them as a component's is.  A body is one relation, or several and the declarations they
//! need.
//!
//! What the application makes is the statement's: its id, span, placement and classes, every
//! place in it the word's as written — so a fault inside it is said where the word is used — and
//! a dimension that is a parameter at the argument it was given, where its callout reads it.
//! The word itself is kept on each relation (`Relation::word`), so a culprit reads `p horizontal
//! q`.

use super::*;
use super::apply::Use;
use std::rc::Rc;
use crate::constraints::{builtin_word, Fixity};
use crate::expr::limits;
use crate::syntax::{Arg, OpArg, Relation, WordDef, Worded, Written};

/// How a word's parameter is read in its body: a number bound in its scope, a selector word put
/// where a word stands (`side: s`), or an entity (#250).
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Param {
    Number,
    Word,
    /// Read where an entity stands — an operand (`P.v parallel up`), an entity in the
    /// parentheses (`level(w)`, `along: w`), a declaration's child — and bound at the use as an
    /// alias of the reference given (`up: std.z`), as an operand is; given a direction word
    /// (`w: up`), that word is put where it stands.
    Entity,
    /// Read only as the whole of another defined word's argument (`a twice(e) b := a square(up:
    /// e) b`): what it is is the inner word's to say, so the use decides by what it is given —
    /// a number where the text is one, else a direction word or a reference.
    Passed,
}

/// Every reference a written relation holds: its operands, the entities in its parentheses and a
/// direction named by reference.
pub(super) fn refs_mut(w: &mut Written) -> Vec<&mut Ref> {
    let mut out: Vec<&mut Ref> = w.ops.iter_mut().collect();
    for a in w.args.iter_mut() {
        match a {
            OpArg::Ent(r) | OpArg::Named(_, Arg::Ref(r)) => out.push(r),
            _ => {}
        }
    }
    out
}

/// Every number a written relation holds as text, with its span: the dimension, a defined word's
/// argument, a pin or a seed written as an expression.
pub(crate) fn texts_mut(w: &mut Written) -> Vec<(&mut String, &mut Span)> {
    fn arg(a: &mut Arg) -> Option<(&mut String, &mut Span)> {
        match a {
            Arg::Dim { text, span } | Arg::SeedExpr { text, span, .. } => Some((text, span)),
            _ => None,
        }
    }
    let mut out = Vec::new();
    for a in w.args.iter_mut() {
        match a {
            OpArg::Dim(text, span) => out.push((text, span)),
            OpArg::Bound { hi, grow, .. } => {
                out.extend(hi.iter_mut().chain(grow.iter_mut()).map(|(t, s)| (t, s)))
            }
            OpArg::Within { lo, hi, .. } => {
                out.extend(std::iter::once(lo).chain(hi).map(|(t, s)| (t, s)))
            }
            OpArg::Over { ends, .. } => out.extend(ends.iter_mut().flatten().map(|(t, s)| (t, s))),
            OpArg::Through(t) => out.extend(t.iter_mut().map(|(t, s)| (t, s))),
            OpArg::Named(_, v) | OpArg::Slot { arg: v, .. } => out.extend(arg(v)),
            OpArg::Vector { parts, .. } => out.extend(parts.iter_mut().filter_map(arg)),
            OpArg::Ent(_) | OpArg::Some { .. } => {}
        }
    }
    out
}

/// The names a number's text reads, as the expression parser sees them.  Read in millimetres so
/// a literal naming its unit parses whatever the file's unit is: only the names are wanted.
fn reads(text: &str) -> BTreeSet<String> {
    let units = Units::with_length("mm").unwrap_or_default();
    expr::parse_in(text, units).map(|p| p.body.deps()).unwrap_or_default()
}

/// Every relation a word's body writes.
fn relations(def: &WordDef) -> impl Iterator<Item = &Written> {
    def.body.iter().filter_map(|st| match &st.kind {
        StmtKind::Relation(r) => r.form.written(),
        _ => None,
    })
}

/// The text a `fix`'s slot is held at.
fn slot_text(a: &Arg) -> Option<String> {
    match a {
        Arg::Dim { text, .. } | Arg::SeedExpr { text, .. } => Some(crate::expr::bare(text)),
        _ => None,
    }
}

/// Whether parameter `p` is read in the word's body only as the whole of a number a `fix` holds
/// (`fix(ratio == 0, advance == advance) f`, #398 D): a use leaving it out then states nothing of
/// that number, as a component's formal left out does, and every other parameter is asked for.
fn only_fixes(def: &WordDef, p: &str) -> bool {
    let mut fixed = false;
    let only = def.body.iter().all(|st| {
        let StmtKind::Relation(r) = &st.kind else { return false };
        let Some(w) = r.form.written() else { return false };
        let mut w = w.clone();
        if w.word.text == "fix" {
            let n = w.args.len();
            w.args.retain(|a| !matches!(a, OpArg::Slot { arg, .. }
                if slot_text(arg).as_deref() == Some(p)));
            // a `fix` of nothing else would state nothing
            if n > 0 && w.args.is_empty() {
                return false;
            }
            fixed |= w.args.len() < n;
        }
        let word = |a: &OpArg| matches!(a, OpArg::Named(_, Arg::Word(v)) if v == p);
        !w.args.iter().any(word) && refs_mut(&mut w).iter().all(|r| r.root.text != p)
            && texts_mut(&mut w).iter().all(|(t, _)| !reads(t).contains(p))
    });
    only && fixed
}

/// How each parameter of a word is read in its body — or, for one read both ways, the fault.
pub(super) fn param_kinds(def: &WordDef) -> Result<BTreeMap<String, Param>, (Span, String)> {
    let mut out: BTreeMap<String, Param> = BTreeMap::new();
    let mut said = |name: &str, how: Param, span: Span| -> Result<(), (Span, String)> {
        if !def.params.iter().any(|p| p.text == name) {
            return Ok(());
        }
        let now = match (out.get(name).copied(), how) {
            (None, h) | (Some(Param::Passed), h) => h,
            (Some(was), Param::Passed) => was,
            (Some(was), h) if was == h => h,
            (Some(Param::Number), _) | (Some(_), Param::Number) => {
                return Err((span, format!(
                    "`{name}` is read as a number and as a word or an entity in `{}`; a \
                     parameter is one or the other",
                    def.word.text
                )))
            }
            // a selector and where an entity stands: a word, put in both places
            _ => Param::Word,
        };
        out.insert(name.to_string(), now);
        Ok(())
    };
    for w in relations(def) {
        let mut w = w.clone();
        for a in &w.args {
            if let OpArg::Named(_, Arg::Word(v)) = a {
                said(v, Param::Word, def.word.span)?
            }
        }
        for r in refs_mut(&mut w) {
            said(&r.root.text, Param::Entity, r.span)?
        }
        // a defined word's argument that is only a parameter's name is passed on to it
        let defined = !builtin_word(&w.word.text, w.fixity);
        for a in &w.args {
            if let OpArg::Named(_, Arg::Dim { text, span }) | OpArg::Dim(text, span) = a {
                let whole = crate::expr::bare(text);
                if defined && crate::syntax::is_name(&whole) {
                    said(&whole, Param::Passed, *span)?
                }
            }
        }
        for (text, span) in texts_mut(&mut w) {
            if defined && crate::syntax::is_name(&crate::expr::bare(text)) {
                continue;
            }
            for name in reads(text) {
                said(&name, Param::Number, *span)?;
            }
        }
    }
    // what a declaration is made of, and the curve an energy is over
    for st in &def.body {
        match &st.kind {
            StmtKind::Decl(d) => {
                for r in d.children.iter().flatten().flat_map(|k| k.refs()) {
                    said(&r.root.text, Param::Entity, r.span)?
                }
            }
            StmtKind::Minimize(m) => said(&m.curve.root.text, Param::Entity, m.curve.span)?,
            // an equation of integrals (§6.25): what it measures and is over, entities; what its
            // numbers read, numbers
            StmtKind::Measured(m) => {
                for r in m.refs() {
                    said(&r.root.text, Param::Entity, r.span)?
                }
                for text in m.numbers() {
                    for name in reads(text) {
                        said(&name, Param::Number, def.word.span)?;
                    }
                }
            }
            _ => {}
        }
    }
    for p in &def.params {
        out.entry(p.text.clone()).or_insert(Param::Number);
    }
    Ok(out)
}

/// **The numbers a file states or imports, by the names it reads them by** (#461 PC1): its own
/// top-level values and groups (the document's outside its `preview`), each `use`d module's under
/// the module's path (`lib.table.L`), and those a `use` lists bare.  Read off the text, so a
/// word's definition is judged as written (`faults`): whether each is a constant, reading no
/// unknown, is the application's to find (`Walk::file_numbers`).
pub(crate) fn file_number_names(p: &crate::syntax::Program, file: Option<usize>)
    -> BTreeSet<String> {
    let numbers = |body: &[crate::syntax::Stmt]| -> Vec<String> {
        body.iter().filter(|st| !previewed(p, st)).filter_map(|st| match &st.kind {
            StmtKind::Param(n) => Some(n.name.text.clone()),
            StmtKind::Group(g) => Some(g.name.text.clone()),
            _ => None,
        }).collect()
    };
    let mut out: BTreeSet<String> = match file {
        None => numbers(&p.root().body).into_iter().collect(),
        Some(k) => numbers(&p.modules[k].root.body).into_iter().collect(),
    };
    for u in p.use_stmts(file) {
        let Some(k) = p.module_named(&u.name) else { continue };
        out.extend(numbers(&p.modules[k].root.body).into_iter().map(|n| format!("{}.{n}", u.name)));
        out.extend(u.names.iter().map(|n| n.text.clone()));
    }
    // and those a function called in it reads (#825)
    out.extend(p.written.aliases(file).map(|(name, ..)| name.to_string()));
    out
}

/// Whether statement `st` of the document stands in its `preview { … }`, which a file using it
/// does not have.  A module's root holds none: `modules::link` leaves its preview out.
pub(super) fn previewed(p: &crate::syntax::Program, st: &crate::syntax::Stmt) -> bool {
    p.preview.is_some_and(|v| v.contains(st.span.lo))
}

/// Whether `name` is one of `numbers` or a member of one, a group (`dims.L` of `dims`).
pub(crate) fn among(numbers: &BTreeSet<String>, name: &str) -> bool {
    numbers.contains(name)
        || name.match_indices('.').any(|(at, _)| numbers.contains(&name[..at]))
}

/// **What is wrong with a word's definition, as written** (§9.9): a word the language keeps for
/// itself, an operand or a parameter named twice, and a body reading anything it was neither
/// given nor declared itself, nor a number of its file (`file_number_names`, #461).  Asked of every
/// definition by `program::words`, used or not; the application asks it too, and applies no
/// definition it faults, so a fault is said once, at the definition.
pub(crate) fn faults(def: &WordDef, numbers: &BTreeSet<String>) -> Vec<(Code, Span, String)> {
    let mut out = Vec::new();
    let word = &def.word.text;
    let place = match def.fixity {
        Fixity::Infix => "between two operands",
        _ => "before its operand",
    };
    if crate::syntax::reserved_word(word) {
        out.push((Code::E071, def.word.span, format!(
            "`{word}` is a word of the language's own, and no relation word may be defined as it"
        )));
    } else if builtin_word(word, def.fixity) {
        out.push((Code::E071, def.word.span, format!(
            "`{word}` is already a constraint word written {place}; a relation word may not be \
             defined over one"
        )));
    }
    let mut seen: BTreeSet<&str> = BTreeSet::new();
    for n in def.operands.iter().chain(&def.params) {
        if !seen.insert(n.text.as_str()) {
            out.push((Code::E001, n.span, format!(
                "`{}` names two of `{word}`'s operands or parameters", n.text
            )));
        }
    }
    let kinds = match param_kinds(def) {
        Ok(k) => k,
        Err((span, m)) => {
            out.push((Code::E040, span, m));
            return out;
        }
    };
    // what the body declares for itself (`private m := point`, a set written in place) it may
    // read
    let locals: BTreeSet<&str> = def.body.iter().filter_map(|st| match &st.kind {
        StmtKind::Decl(d) => Some(d.name.key().text.as_str()),
        other => other.bound_name().map(|n| n.text.as_str()),
    }).collect();
    let reach = |name: &str| format!(
        "`{name}` is not an operand or a parameter of `{word}`: a relation word reads only what \
         it is given (§5)"
    );
    // a number read that is neither a parameter nor its file's — whose names what the word is given
    // hides, a member of one with it, and what it declares a member (#1865, `Vals::draw`)
    let outside = |name: &str| {
        let root = super::values::head(name);
        let own = locals.contains(root) && root.len() < name.len()
            || def.operands.iter().chain(&def.params).any(|n| n.text == root);
        !def.params.iter().any(|p| p.text == name) && (own || !among(numbers, name))
    };
    let known = |r: &Ref| {
        let root = r.root.text.as_str();
        def.operands.iter().any(|o| o.text == root)
            || locals.contains(root)
            || match kinds.get(root) {
                Some(Param::Entity | Param::Passed) => true,
                Some(Param::Word) => r.path.is_empty(),
                _ => false,
            }
            || r.direction_word().is_some()
    };
    for st in &def.body {
        match &st.kind {
            StmtKind::Relation(rel) => {
                let Some(w) = rel.form.written() else { continue };
                let mut w = w.clone();
                for r in refs_mut(&mut w) {
                    if !known(r) {
                        out.push((Code::E101, r.span, reach(&crate::syntax::ref_text(r))));
                    }
                }
                // an operand or a local passed whole to another word, as an entity (#250)
                let defined = !builtin_word(&w.word.text, w.fixity);
                for (text, span) in texts_mut(&mut w) {
                    let whole = &*crate::expr::bare(text);
                    if defined && crate::syntax::is_name(whole)
                        && (def.operands.iter().any(|o| o.text == whole) || locals.contains(whole))
                    {
                        continue;
                    }
                    for name in reads(text) {
                        if outside(&name) {
                            out.push((Code::E101, *span, reach(&name)));
                        }
                    }
                }
            }
            StmtKind::Decl(d) => {
                for r in d.children.iter().flatten().flat_map(|k| k.refs()) {
                    if !known(r) {
                        out.push((Code::E101, r.span, reach(&crate::syntax::ref_text(r))));
                    }
                }
            }
            // an equation of integrals reads what it is given and the points its integrals bind
            // (§6.25), and its numbers the word's
            StmtKind::Measured(m) => {
                for r in m.refs() {
                    if !known(r) {
                        out.push((Code::E101, r.span, reach(&crate::syntax::ref_text(r))));
                    }
                }
                for text in m.numbers() {
                    for name in reads(text) {
                        if outside(&name) {
                            out.push((Code::E101, def.word.span, reach(&name)));
                        }
                    }
                }
            }
            // an energy is over an operand, and its integrand reads the point it runs along, its
            // tangent and the word's numbers (#121)
            StmtKind::Minimize(m) => {
                if !known(&m.curve) {
                    out.push((Code::E101, m.curve.span, reach(&crate::syntax::ref_text(&m.curve))));
                }
                for t in &m.terms {
                    let bound = |name: &str| {
                        let root = name.split('.').next().unwrap_or(name);
                        root == t.point.text
                            || [&t.tangent, &t.curvature].into_iter().flatten().any(|n| n.text == root)
                    };
                    for name in reads(&t.body) {
                        if !bound(&name) && !def.params.iter().any(|p| p.text == name) {
                            out.push((Code::E101, t.body_span, reach(&name)));
                        }
                    }
                }
            }
            _ => {}
        }
    }
    out
}

/// **A number given as a bound** (§6.25): `<= 2kg` read as the comparison and its number.
fn bound_of(text: &str) -> Option<(crate::syntax::Cmp, String)> {
    let t = text.trim();
    // `<=` or `>=` alone: `in` begins names (`inner`), and an interval is no bound here
    let c = crate::syntax::Cmp::of(t.get(..2)?).filter(|c| *c != crate::syntax::Cmp::In)?;
    Some((c, t[2..].trim().to_string()))
}

/// **A word's body with each parameter given as a bound compared by it** (§6.25): an equation
/// whose side is the parameter alone (`integral(…) == m`) turned into the bound, `<=` or `>=` as
/// the parameter stands; a relation stating the parameter as its number (`a distance(d) b`)
/// bounded by it.  A parameter bounded that no comparison of the body states is refused: the
/// bound would bound nothing.
fn bound_through(body: &mut [Stmt], bounds: &BTreeMap<String, crate::syntax::Cmp>, word: &str)
    -> Result<(), String>
{
    use crate::syntax::Measuring;
    let mut used: BTreeSet<&str> = BTreeSet::new();
    let alone = |m: &Measuring| match m {
        Measuring::Number { text, .. } => bounds.get_key_value(&crate::expr::bare(text)),
        _ => None,
    };
    for st in body.iter_mut() {
        match &mut st.kind {
            StmtKind::Measured(m) if m.cmp.is_none() => {
                if let Some((name, &c)) = alone(&m.rhs) {
                    m.cmp = Some(c);
                    used.insert(name.as_str());
                } else if let Some((name, &c)) = alone(&m.lhs) {
                    m.cmp = Some(c.turned().expect("a bound is one-sided"));
                    used.insert(name.as_str());
                }
            }
            StmtKind::Relation(r) => {
                let Some(w) = r.form.written_mut() else { continue };
                if w.args.iter().any(|a| matches!(a, OpArg::Bound { .. })) {
                    continue;
                }
                let at = w.args.iter().position(|a| {
                    matches!(a, OpArg::Dim(t, _) if bounds.contains_key(&crate::expr::bare(t)))
                });
                if let Some(k) = at {
                    let OpArg::Dim(t, span) = &w.args[k] else { unreachable!("a number") };
                    let (name, &c) = bounds.get_key_value(&crate::expr::bare(t)).expect("a bound");
                    used.insert(name.as_str());
                    let span = *span;
                    w.args.insert(k, OpArg::Bound { cmp: c, span, hi: None, grow: None });
                }
            }
            _ => {}
        }
    }
    match bounds.keys().find(|n| !used.contains(n.as_str())) {
        Some(n) => Err(format!("`{n}` is given as a bound, and `{word}` compares nothing with it: \
                                a bound is given to a number the word states")),
        None => Ok(()),
    }
}

/// A defined word's argument in a body, as the use puts it in: a word or a direction word
/// given for a parameter it names whole, or a number not affine where it is read, written in.
fn pass_on(text: &mut String, words: &BTreeMap<&str, &str>, texts: &BTreeMap<&str, String>) {
    if let Some(given) = words.get(crate::expr::unhomed(text).trim()) {
        *text = given.to_string();
    } else if !texts.is_empty() {
        *text = substitute_with(text, |w| texts.get(w).cloned());
    }
}

/// The parameters a use gives, by label (§4.1) or, to a word of one, bare — each name to the
/// text it was given and where — or why they are not the word's, and where in the use.
pub(super) fn word_args(
    def: &WordDef,
    kinds: &BTreeMap<String, Param>,
    given: &Written,
) -> Result<(BTreeMap<String, (String, Span)>, BTreeMap<String, crate::syntax::Cmp>),
            (Code, Span, String)> {
    let word = &def.word.text;
    let mut values: BTreeMap<String, (String, Span)> = BTreeMap::new();
    let mut bounds: BTreeMap<String, crate::syntax::Cmp> = BTreeMap::new();
    // a bound given bare (`mass(<= 2kg) arm`) is the number after it, bounded (§6.25)
    let bare = given.args.iter().filter(|a| !matches!(a, OpArg::Bound { .. })).count();
    let mut bounded: Option<crate::syntax::Cmp> = None;
    for a in &given.args {
        if let OpArg::Bound { cmp, hi: None, grow: None, .. } = a {
            bounded = Some(*cmp);
            continue;
        }
        let cmp = bounded.take();
        match a {
            OpArg::Named(n, Arg::Dim { text, span }) => {
                if !def.params.iter().any(|p| p.text == n.text) {
                    let m = format!("`{word}` has no parameter `{}`", n.text);
                    return Err((Code::E040, n.span, m));
                }
                // a labelled bound is its text's (`moment(i: <= I, …)`)
                let text = match bound_of(text) {
                    Some((c, rest)) => {
                        bounds.insert(n.text.clone(), c);
                        rest
                    }
                    None => text.clone(),
                };
                if values.insert(n.text.clone(), (text, *span)).is_some() {
                    return Err((Code::E040, n.span, format!("`{}` is given twice", n.text)));
                }
            }
            // a word of one parameter takes it bare, as a built-in takes its one number
            // (#463); of more, which is which is said by label
            OpArg::Dim(text, span) => {
                let (code, m) = match (def.params.as_slice(), bare) {
                    ([p], 1) => {
                        // bounded by the `Bound` before it, or by its own text's
                        let (c, text) = match (cmp, bound_of(text)) {
                            (_, Some((c, rest))) => (Some(c), rest),
                            (c, None) => (c, text.clone()),
                        };
                        values.insert(p.text.clone(), (text, *span));
                        if let Some(c) = c {
                            bounds.insert(p.text.clone(), c);
                        }
                        continue;
                    }
                    ([], _) => (Code::E040, format!("`{word}` has no parameters")),
                    ([p, ..], _) => (Code::E004, format!(
                        "a relation word's parameters are given by label where it has more \
                         than one: `{word}({}: {text}, …)`",
                        p.text
                    )),
                };
                return Err((code, *span, m));
            }
            _ => {
                let m = format!("`{word}` takes its parameters by label");
                return Err((Code::E040, given.word.span, m));
            }
        }
    }
    if let Some(p) = def.params.iter()
        .find(|p| !values.contains_key(&p.text) && !only_fixes(def, &p.text)) {
        let m = format!("`{word}` needs `{}`: `{word}({}: …)`", p.text, p.text);
        return Err((Code::E040, given.word.span, m));
    }
    for (name, (text, span)) in &values {
        let bare = crate::expr::bare(text);
        if kinds.get(name) == Some(&Param::Word) && !crate::syntax::is_name(&bare)
            && crate::constraints::Toward::of(&bare).is_none()
        {
            let m = format!("`{name}` is a word in `{word}`, not `{text}`");
            return Err((Code::E040, *span, m));
        }
    }
    Ok((values, bounds))
}

/// What a word's body is walked with (`Walk::word_opened`): what `Walk::apply` is given.
struct Opened {
    app: super::apply::Application,
    body: Vec<Stmt>,
    dims: BTreeMap<String, Span>,
    walks: [super::apply::Pass; 1],
    worded: Worded,
}

impl<'a> Walk<'a> {
    /// **A statement written with a word a file defines, applied** — `true` where the statement
    /// is such a use, whatever became of it; `false` for a relation in the language's own words.
    /// What it cannot be is said once, at the word as written.
    pub(super) fn apply_word(
        &mut self,
        st: &Stmt,
        rel: &Relation,
        path: &[PathStep],
        scope: &Scope,
        depth: usize,
    ) -> bool {
        let used = match rel.form.written() {
            Some(w) if !builtin_word(&w.word.text, w.fixity) => w,
            _ => return false,
        };
        let u = Use { st, rel, path, scope, at: used.word.span };
        if let Some(opened) = self.word_opened(&u, used) {
            let Opened { app, body, dims, walks, worded } = *opened;
            self.apply(&u, app, body, &dims, &walks, worded, depth);
            self.words.applying.pop();
        }
        true
    }

    /// What the body of the word `used` is walked with for its use `u`, the word one being
    /// applied: `None` where it cannot be, said.  Never inlined (`Walk::body_opened`).
    #[inline(never)]
    fn word_opened(&mut self, u: &Use, used: &Written) -> Option<Box<Opened>> {
        let scope = u.scope;
        // a word reached again inside its own application is defined in terms of itself, said
        // where the outermost use is written
        let outer = self.words.applying.first().map_or(used.word.span, |(_, s)| *s);
        let Some(k) = self.prog.resolve_word(&used.word.text, used.fixity, scope.module) else {
            let m = self.no_word(used, scope.module);
            self.once(Code::E102, used.word.span, m);
            return None;
        };
        let applying = &self.words.applying;
        if applying.iter().any(|(j, _)| *j == k) {
            let m = format!("`{}` is defined in terms of itself", used.word.text);
            self.once(Code::E003, outer, m);
            return None;
        }
        // each is applied within the last, on the stack (#1951)
        if applying.len() >= MAX_DEPTH {
            let m = format!("relation words are more than {MAX_DEPTH} deep here, each defined by \
                             the next: `{}` is past that", used.word.text);
            self.once(Code::E103, outer, m);
            self.sets.cut = true;
            return None;
        }
        let Some(kinds) = self.word_kinds(k) else { return None };
        let def = &self.prog.words[k];
        // a number given as a bound (`claim mass(<= 2kg) arm`, §6.25): its number bound as the
        // parameter, and the body's comparisons with it turned into that bound
        let (values, bounds) = match word_args(def, &kinds, used) {
            Ok(given) => given,
            Err((code, at, m)) => {
                self.once(code, at, m);
                return None;
            }
        };
        // the numbers, bound as the body's own, worked out where the statement is written; the
        // entities, each the reference given or a direction word put where it stands (#250)
        let mut vals: BTreeMap<String, Aff> = BTreeMap::new();
        let mut dims: BTreeMap<String, Span> = BTreeMap::new();
        let mut words: BTreeMap<&str, &str> = BTreeMap::new();
        // a number over a face family's running number that is not affine in it, or over the
        // geometry a station was given, written into the body as text: worked out at each
        // station (#243 L5, L8), as a component's is
        let mut texts: BTreeMap<&str, String> = BTreeMap::new();
        let mut entities: Vec<(&str, Ref)> = Vec::new();
        // what names something, whose number it would be taken off it
        let bare: BTreeMap<&str, String> = values.iter()
            .map(|(n, (t, _))| (n.as_str(), crate::expr::unhomed(t))).collect();
        // whether something given is refused, which what the body makes of it does not repeat
        let mut refused = false;
        for (name, (text, span)) in &values {
            let kind = kinds.get(name).copied().unwrap_or(Param::Number);
            let number = match kind {
                Param::Number | Param::Passed if limits::written(text, self.units) => {
                    Some(self.own_number(*span, scope).and_then(|own| {
                        super::values::value_minted(text, &*scope.vals, self.units, &own)
                    }).inspect(|a| self.limited(a)))
                }
                Param::Number => Some(value_aff(text, &*scope.vals, self.units)),
                Param::Passed => value_aff(text, &*scope.vals, self.units).ok().map(Ok),
                _ => None,
            };
            match number {
                Some(Ok(v)) => {
                    vals.insert(name.clone(), v.given());
                    dims.insert(name.clone(), *span);
                }
                Some(Err(e)) => match self.held_text(text, &scope.vals, scope)
                    .or_else(|| self.station_text(text, *span, &scope.vals, scope)) {
                    Some(t) => {
                        texts.insert(name.as_str(), format!("({})", t.trim()));
                    }
                    None => {
                        self.once(super::values::code_of(&e), *span, format!("`{text}`: {e}"));
                        refused = true;
                    }
                },
                None if kind == Param::Word
                    || (crate::constraints::Toward::of(&bare[name.as_str()]).is_some()
                        && !self.names_here(&bare[name.as_str()], scope)) =>
                {
                    words.insert(name.as_str(), bare[name.as_str()].as_str());
                }
                None => match crate::syntax::reference_at(&bare[name.as_str()], span.lo as usize) {
                    Some(r) => entities.push((name.as_str(), r)),
                    None => {
                        let m = format!(
                            "`{name}` is an entity in `{}`: a name or a direction word, not \
                             `{text}`",
                            def.word.text
                        );
                        self.once(Code::E040, *span, m);
                        refused = true;
                    }
                },
            }
        }
        // each number what the body reads it as, said of the one given and here (#1970)
        let is = vals.iter().map(|(n, a)| (n.clone(), a.dim)).collect();
        for (name, wants) in self.misgiven(k, &is).iter() {
            if let (Err(why), (text, at)) = (is[name].require(*wants, name), &values[name]) {
                self.once(Code::E103, *at, format!("`{}`: {why}", crate::expr::unhomed(text)));
            }
            refused = true;
        }
        // a declared parameter a text written in reads (`b offset(dx: 2mm, dy: lift) a`, `lift`
        // a part's formal over `t`) is the document's, carried in by the use: the body reads it
        // by name as the use's statement would (#391 S4) — and one a number given reads, so the
        // number written into the body says the name's dimension (`moment(i: bm * …)`, §6.25)
        let mut carried: BTreeMap<String, Aff> = BTreeMap::new();
        let frees: Vec<String> = vals.values().filter_map(|a| a.free.clone()).collect();
        for n in frees {
            let found = crate::expr::Env::value(&*scope.vals, &n);
            if let Some(a) = found.filter(|a| a.free.as_ref() == Some(&n)) {
                carried.entry(n).or_insert(a);
            }
        }
        for n in texts.values().flat_map(|t| reads(t)) {
            if let Some(p) = self.parameters.get(&n) {
                let a = Aff::free(n.clone(), p.dim);
                carried.entry(n).or_insert(a);
            }
        }
        // (of one given what is refused, its operands alone are read, which may be wrong as well)
        let mut body = if refused { Vec::new() } else { def.body.clone() };
        for st in body.iter_mut() {
            let StmtKind::Relation(r) = &mut st.kind else { continue };
            let Some(w) = r.form.written_mut() else { continue };
            // a number left out is one the use does not state (`only_fixes`)
            w.args.retain(|a| !matches!(a, OpArg::Slot { arg, .. } if slot_text(arg)
                .is_some_and(|t| !values.contains_key(&t)
                    && def.params.iter().any(|p| p.text == t))));
            let defined = !builtin_word(&w.word.text, w.fixity);
            for a in w.args.iter_mut() {
                match a {
                    OpArg::Named(_, Arg::Word(v)) => {
                        if let Some(given) = words.get(v.as_str()) {
                            *v = given.to_string();
                        }
                    }
                    // passed on to another word as it stands, by label or bare
                    OpArg::Named(_, Arg::Dim { text, .. }) => pass_on(text, &words, &texts),
                    OpArg::Dim(text, _) if defined => pass_on(text, &words, &texts),
                    OpArg::Dim(text, _)
                    | OpArg::Slot { arg: Arg::Dim { text, .. } | Arg::SeedExpr { text, .. }, .. }
                        if !texts.is_empty() =>
                    {
                        *text = substitute_with(text, |w| texts.get(w).cloned());
                    }
                    _ => {}
                }
            }
            for r in refs_mut(w) {
                if let Some(given) = words.get(r.root.text.as_str()).filter(|_| r.path.is_empty()) {
                    r.root.text = given.to_string();
                }
            }
        }
        if let Err(m) = bound_through(&mut body, &bounds, &def.word.text) {
            if !refused {
                self.once(Code::E040, used.word.span, m);
                return None;
            }
        }
        // each operand's interface, where the head types it ([0.217]); the numbers it declares,
        // read where the use is written and bound as the body's own under the operand's name
        // (`s.d`), as a typed formal's are
        let shapes: Vec<_> = used.ops.iter().take(def.operands.len()).enumerate()
            .map(|(k, given)| self.word_shape(def, k)
                .map(|shape| (shape, crate::syntax::ref_text(given))))
            .collect();
        for ((operand, given), shape) in def.operands.iter().zip(&used.ops).zip(&shapes) {
            if let Some((shape, actual)) = shape {
                self.interface_numbers(shape, actual, &operand.text, &scope.vals, &mut vals,
                                       given.span);
            }
        }
        let at = used.word.span;
        // its parameters over the constants of the file it is written in (#461)
        let (constants, unknowns) = self.file_numbers(def.module);
        let mut given = Vals::over_with(constants, vals);
        def.operands.iter().chain(&def.params).for_each(|n| given.bind(&n.text));
        carried.into_iter().for_each(|(n, a)| given.carry(n, a));
        let forbidden = super::Outside { unknowns, ..Default::default() };
        let closure = Scope { closed: true, module: def.module, vals: Rc::new(given), forbidden,
                              ..Scope::default() };
        let app = self.begin(u, &closure);
        for ((operand, given), shape) in def.operands.iter().zip(&used.ops).zip(shapes) {
            // typed by an interface ([0.217]): held to it as a call is to a typed formal, and the
            // body reads only what the interface declares
            let Some((shape, actual)) = shape else {
                self.bind_to_use(&app, &operand.text, given.clone(), u);
                continue;
            };
            let key = format!("{}{}", app.prefix(), operand.text);
            self.words.use_aliases.insert(key.clone());
            self.words.arguments.insert(key.clone());
            self.bind_typed(shape, &key, given, u.scope, given.span, crate::syntax::Ty::Group, actual);
        }
        for (name, given) in entities {
            self.bind_to_use(&app, name, given, u);
        }
        let walks = [self.inherited_twin(&app, u).into()];
        let worded = Worded {
            word: used.word.text.clone(),
            ops: used.ops.clone(),
            args: crate::syntax::written_parts(&used.args, false).0.join(", "),
            sets: Vec::new(),
            through: Vec::new(),
            laid: None,
            span: at,
        };
        self.words.applying.push((k, outer));
        Some(Box::new(Opened { app, body, dims, walks, worded }))
    }

    /// Whether `name` is something declared or bound where `scope` reads it — a formal called
    /// `up` given on (`square(up: up)`) is that formal, not the direction word, and so is an axis
    /// `down` the body declares, above the statement or below it.
    fn names_here(&self, name: &str, scope: &Scope) -> bool {
        scope.prefixes.iter().any(|p| {
            let key = format!("{p}{name}");
            self.names.contains(&key) || self.directions.contains(&key)
                || self.aliases.iter().any(|(a, _, _)| *a == key)
        })
    }

    /// Every direction word `body` declares a thing by, under `prefix` — see `directions`.
    pub(super) fn directions_of(&mut self, body: &[Stmt], prefix: &str) {
        for st in body {
            match &st.kind {
                StmtKind::Block(b) => self.directions_of(&b.body, prefix),
                StmtKind::Param(_) => {}
                kind => {
                    let name = kind.bound_name().map(|n| n.text.as_str());
                    if let Some(n) = name.filter(|n| crate::constraints::Toward::of(n).is_some()) {
                        self.directions.insert(format!("{prefix}{n}"));
                    }
                }
            }
        }
    }

    /// How each parameter of word `k` is read in its body, worked out once a walk; `None` for a
    /// definition `faults` refuses — said where it is written (`program::words`), not again at
    /// every statement that writes it.
    fn word_kinds(&mut self, k: usize) -> Option<Rc<BTreeMap<String, Param>>> {
        let prog = self.prog;
        let def = &prog.words[k];
        self.words.kinds
            .entry(k)
            .or_insert_with(|| match faults(def, &file_number_names(prog, def.module)).is_empty() {
                true => param_kinds(def).ok().map(Rc::new),
                false => None,
            })
            .clone()
    }

    /// Why a word that is no constraint of the language's names nothing here — with the import
    /// that would make it one where a module defines it: one the file uses first, then any linked
    /// at all (the standard library is linked wherever any file says `use std`).
    pub(super) fn no_word(&self, w: &Written, from: Option<usize>) -> String {
        let word = &w.word.text;
        let used = self.prog.uses_of(from);
        let defining: Vec<&str> = self.prog.words.iter()
            .filter(|d| d.word.text == *word && d.fixity == w.fixity)
            .filter_map(|d| d.module.map(|k| self.prog.modules[k].name.as_str()))
            .collect();
        // where nothing linked defines it, a module under `std` that does
        let found = defining.iter().find(|p| used.contains(p)).or(defining.first()).copied();
        if let Some(path) = found.or_else(|| crate::library::home("std", word)) {
            return format!("`{path}` defines `{word}`: import it, `use {path} ({word})`");
        }
        let other = match w.fixity {
            Fixity::Infix => Fixity::Prefix,
            _ => Fixity::Infix,
        };
        if builtin_word(word, other) || self.prog.resolve_word(word, other, from).is_some() {
            return match other {
                Fixity::Prefix => format!("`{word}` stands before its one operand: `{word} x`"),
                _ => format!("`{word}` stands between two operands: `a {word} b`"),
            };
        }
        format!("no relation word `{word}`")
    }
}
