//! **A part's file keeps its own unit** (#61, [0.383]): a number with no unit on it is one of the
//! unit of the file it is written in, millimetres where the file names none, whatever the drawing
//! using the file is in.
//!
//! Where a drawing and the files it uses name more than one unit, each expression is written
//! before anything reads it as said in its file (`expr::home`, `#unit.mm.120(…)`), and nothing is
//! done to any other drawing.  What takes a plain number for a length reads it in the unit of the
//! file it stands in, and refuses one from a file of another (`Aff::taken`), which is said here in
//! the names and the lines of the source (`Homes::said`).
//!
//! The walk is the object schema's, as `numbers`' is.

use crate::archive::Wire;
use crate::expr::{Home, UNIT};
use crate::program::Elaborated;
use crate::syntax::{self, Arg, Decl, FaceSet, InstVal, KidSeed, Program, Span, Stmt, StmtKind};
use crate::units::{Dim, Units};
use std::any::Any;
use std::collections::BTreeMap;

/// What each file's plain numbers are in, `None` the document's: empty where all are in one unit,
/// and without the files that name none (`file`).
#[derive(Clone, Debug, Default)]
pub(crate) struct Homes(BTreeMap<Option<usize>, Home>);

/// The unit a file's own body names, its first.
fn named(body: &[Stmt]) -> Option<&str> {
    body.iter().find_map(|st| match &st.kind {
        StmtKind::Unit(n) if Units::with_length(&n.text).is_ok() => Some(n.text.as_str()),
        _ => None,
    })
}

/// The unit a file is in as it is linked, `body` its top level: what it names outside its
/// `preview { … }`, or else what the preview does, since a part is the size used that it is
/// opened.
/// A file of `std` that names none has none: it is definitions carrying no length of their own,
/// which take their caller's.
pub(crate) fn file(name: &str, body: &[Stmt], preview: Option<Span>) -> Option<String> {
    let within = |st: &&Stmt| preview.is_some_and(|p| p.contains(st.span.lo));
    let (own, shown): (Vec<_>, Vec<_>) = body.iter().partition(|st| !within(st));
    let of = |sts: Vec<&Stmt>| sts.into_iter()
        .find_map(|st| named(std::slice::from_ref(st)).map(str::to_string));
    of(own).or_else(|| of(shown))
        .or_else(|| (!crate::modules::is_std(name)).then(|| "mm".to_string()))
}

impl Homes {
    fn of(p: &Program) -> Homes {
        let own = named(&p.root().body).unwrap_or("mm");
        let Ok(units) = Units::with_length(own) else { return Homes::default() };
        let mut files = vec![(None, own)];
        files.extend(p.modules.iter().enumerate()
            .filter_map(|(k, m)| Some((Some(k), m.unit.as_deref()?))));
        if files.iter().all(|(_, u)| *u == own) {
            return Homes::default();
        }
        Homes(files.into_iter().filter_map(|(file, name)| {
            Some((file, Home::named(name, units)?))
        }).collect())
    }

    /// `file`'s, said at `at`.
    pub fn at(&self, file: Option<usize>, at: Span) -> Option<Home> {
        self.0.get(&file).map(|h| h.said_at(at.lo))
    }

    /// `text`, written at `at` of `file`, said to be.
    pub fn wrap(&self, file: Option<usize>, at: Span, text: &str) -> String {
        self.at(file, at).map_or_else(|| text.to_string(), |h| h.wrap(text))
    }
}

impl Program {
    /// A name given alone as an argument at `at`, `text`: one that stands in the file the call is
    /// written in, whatever file its number was said in.
    pub(crate) fn stands(&self, at: Span, text: String) -> String {
        let file = self.modules.iter().rposition(|m| m.base <= at.lo as usize);
        self.homes.at(file, at).map_or(text.clone(), |h| h.seat(&text))
    }
}

/// `p` with every number said in its file, where its files name more than one unit.
pub(crate) fn said(p: &Program) -> Option<Program> {
    let homes = Homes::of(p);
    if homes.0.is_empty() {
        return None;
    }
    let mut q = p.clone();
    let root = q.components.len().saturating_sub(1);
    for (k, c) in q.components.iter_mut().enumerate() {
        let file = if k == root { None } else { c.module };
        let span = c.span;
        homes.write(c, file, span);
    }
    for (k, m) in q.modules.iter_mut().enumerate() {
        homes.write(&mut m.root, Some(k), Span::default());
    }
    for w in &mut q.words {
        let (file, span) = (w.module, w.span);
        homes.write(w, file, span);
    }
    for i in &mut q.interfaces {
        let (file, span) = (i.module, i.span);
        homes.write(i, file, span);
    }
    q.homes = homes;
    Some(q)
}

impl Homes {
    fn write(&self, x: &mut (impl Wire + 'static), file: Option<usize>, span: Span) {
        if !self.0.contains_key(&file) {
            return;
        }
        let mut at = span;
        // how many conditions of a set of faces come next: comparisons, no number of a slot
        let mut conds = 0;
        // whether the relation read is a step, and the argument next the plane it is measured in
        let (mut step, mut plane) = (false, false);
        x.each(&mut |any: &mut dyn Any| {
            let wrap = |t: &mut String| {
                // a point's seed, `hint((x, y))`: each of its numbers
                let whole = t.trim();
                let commas = whole.starts_with('(').then(|| crate::expr::call_ends(whole, 0))
                    .flatten().filter(|(z, at)| z + 1 == whole.len() && !at.is_empty());
                if let Some((z, commas)) = commas {
                    let cuts: Vec<usize> = [0].into_iter().chain(commas).chain([z]).collect();
                    let parts: Vec<String> = cuts.windows(2)
                        .map(|w| self.wrap(file, at, whole[w[0] + 1..w[1]].trim())).collect();
                    *t = format!("({})", parts.join(", "));
                    return;
                }
                // a number a word is given bounded, `i: <= I`
                let said = t.trim_start();
                let n = if said.starts_with("<=") || said.starts_with(">=") { 2 } else { 0 };
                let (cmp, said) = said.split_at(n);
                if !said.trim().is_empty() {
                    *t = format!("{cmp}{}{}", if n > 0 { " " } else { "" },
                                 self.wrap(file, at, said));
                }
            };
            // a number written alone is one of the file's as much as an expression is
            let number = |v: f64, t: &mut Option<String>| match t {
                Some(t) => wrap(t),
                None if v != 0.0 => *t = Some(self.wrap(file, at, &syntax::num(v))),
                None => {}
            };
            if let Some(st) = any.downcast_ref::<Stmt>() {
                at = st.span;
            } else if let Some(f) = any.downcast_ref::<FaceSet>() {
                conds = f.conds.len();
            } else if let Some((t, _)) = any.downcast_mut::<(String, Span)>() {
                match conds {
                    0 => wrap(t),
                    _ => conds -= 1,
                }
            } else if let Some(d) = any.downcast_mut::<Decl>() {
                if d.kind != crate::model::EntKind::Spline {
                    for (t, v) in d.seed_text.iter_mut().zip(&d.seed) { number(*v, t); }
                }
            } else if let Some(k) = any.downcast_mut::<KidSeed>() {
                if !k.axis {
                    for (t, v) in k.text.iter_mut().zip(&k.v) { number(*v, t); }
                }
            } else if let Some(v) = any.downcast_mut::<InstVal>() {
                if let InstVal::Expr(t) | InstVal::Hint(t, _) = v { wrap(t); }
            } else if let Some(w) = any.downcast_ref::<syntax::Written>() {
                step = w.word.text == "step";
            } else if let Some(a) = any.downcast_mut::<Arg>() {
                match a {
                    // (`step(du: 5, from: P)`: the plane's name, no number of a slot)
                    Arg::Dim { .. } if std::mem::take(&mut plane) => {}
                    Arg::Dim { text, .. } | Arg::SeedExpr { text, .. } => wrap(text),
                    // (nothing is nothing in any unit)
                    Arg::Seed { value, dim, whose, .. } if dim.is_scalar() && *value != 0.0 => {
                        *whose = self.at(file, at).map(|h| Box::new(h.whose()));
                    }
                    _ => {}
                }
            } else if let Some(d) = any.downcast_mut::<syntax::ParamDecl>() {
                // a name for another is what the other is, unless it is said to be of a type
                let named = d.input.is_none() && crate::flatten::is_reference(&d.text);
                if !named { wrap(&mut d.text); }
            } else if let Some(o) = any.downcast_mut::<syntax::OpArg>() {
                match o {
                    syntax::OpArg::Dim(t, _) => wrap(t),
                    syntax::OpArg::Named(n, Arg::Dim { .. }) => {
                        plane = step && n.text == "from";
                    }
                    _ => {}
                }
            } else if let Some(m) = any.downcast_mut::<syntax::Measuring>() {
                if let syntax::Measuring::Number { text, .. } = m { wrap(text); }
            } else if let Some(c) = any.downcast_mut::<syntax::CurveSpec>() {
                wrap(&mut c.domain.0);
                wrap(&mut c.domain.1);
                if let Some((_, (a, b))) = &mut c.second {
                    wrap(a);
                    wrap(b);
                }
            }
        });
    }
}

/// **`text` taken by a slot of dimension `want` and kept in the drawing**, which knows no file
/// (`expr::explicit`): its names the drawing's.
pub(crate) fn kept(sk: &crate::model::Sketch, text: &str, want: Dim) -> Result<String, String> {
    crate::expr::explicit(text, want, sk.units, &|n| {
        sk.declared.get(n).map(|d| d.dim).or_else(|| sk.parameters.get(n).map(|p| p.dim))
            .or_else(|| sk.held.get(n).map(|h| h.dim))
    })
}

/// What the elaboration of a program written by `said` made, as made of `source`.
pub(crate) fn of(source: &Program, mut e: Elaborated) -> Elaborated {
    let quoted = |t: &str| crate::numbers::shown(&places(source, t));
    for d in &mut e.diags { d.message = quoted(&d.message); }
    for c in &mut e.value_claims { c.text = quoted(&c.text); }
    for c in &mut e.measured_claims { c.text = quoted(&c.text); }
    for c in &mut e.face_claims { c.text = quoted(&c.text); }
    e.program = source.clone();
    e
}

/// `message` with each place a number is refused from (`#unit.mm.120()`) said by what is written
/// there: `` `bore := 10`, line 3 of `dims`, ``.
fn places(p: &Program, message: &str) -> String {
    let mut out = String::new();
    let mut rest = message;
    while let Some(k) = rest.find("()").filter(|_| rest.contains(UNIT)) {
        let (head, tail) = rest.split_at(k);
        let at = head.rfind(UNIT)
            .and_then(|i| Some((i, head[i + UNIT.len()..].split_once('.')?.1.parse().ok()?)));
        match at {
            Some((i, at)) => {
                out.push_str(&head[..i]);
                out.push_str(&place(p, at));
            }
            None => out.push_str(&rest[..k + 2]),
        }
        rest = &tail[2..];
    }
    out + rest
}

fn place(p: &Program, at: usize) -> String {
    let (text, at, file) = match p.modules.iter().rev().find(|m| m.base <= at) {
        Some(m) => (m.text.as_str(), at - m.base, format!(" of `{}`", m.name)),
        None => (p.text(), at, String::new()),
    };
    let from = text[..at.min(text.len())].rfind('\n').map_or(0, |i| i + 1);
    let line = text[from..].lines().next().unwrap_or("");
    let said = line.split("//").next().unwrap_or("").trim();
    format!("`{said}`, line {}{file},", text[..from].matches('\n').count() + 1)
}
