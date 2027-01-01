//! **What a document is does not turn on how it is spelt** (#61 §3): the names it gives, the order
//! its definitions stand in, and its statements written as the printer writes them.  Laws, held
//! over the library's documents beside `guarantees.rs`'s.

use std::collections::{BTreeMap, BTreeSet};

use gcs_core::program::{elaborate, Elaborated};
use gcs_core::syntax::{self, Chained, Component, Program, Span, Stmt, StmtKind, Tint};

use crate::guarantees::{differ_in_order, examples, held_of, linked, respelt, sampled};

/// The document `text`, `name`'s respelt, elaborated beside the modules `name` reads: or why not.
fn read_as(name: &str, text: &str) -> Result<Elaborated, String> {
    let (_, errors) = syntax::parse(text);
    if let Some(d) = errors.first() {
        return Err(format!("does not parse: {} at `{}`", d.message, line_at(text, d.span)));
    }
    let path = examples().join(name);
    let e = elaborate(&linked(text, name, path.parent().unwrap()));
    let refused = e.errors().next()
        .map(|d| format!("is refused: {} at `{}`", d.message, line_at(text, d.span)));
    refused.map_or(Ok(e), Err)
}

fn line_at(text: &str, at: Span) -> &str {
    let lo = (at.lo as usize).min(text.len());
    text[text[..lo].rfind('\n').map_or(0, |i| i + 1)..].lines().next().unwrap_or_default()
}

/// `text` with each span of `edits`, none over another, written as it says.
fn edited(text: &str, mut edits: Vec<(Span, String)>) -> String {
    edits.sort_by_key(|(s, _)| s.lo);
    let (mut out, mut at) = (String::new(), 0usize);
    for (s, with) in edits {
        out.push_str(&text[at..s.lo as usize]);
        out.push_str(&with);
        at = s.hi as usize;
    }
    out + &text[at..]
}

/// The names a document gives: what it defines, and what its components are given by.
fn given(prog: &Program) -> BTreeSet<String> {
    let own = |c: &&Component| c.module.is_none();
    let mut out: BTreeSet<String> = syntax::highlight(prog.text()).into_iter()
        .filter(|(t, _)| *t == Tint::Def).map(|(_, s)| s.slice(prog.text()).to_string()).collect();
    for c in prog.components.iter().filter(own) {
        out.extend(c.name.iter().chain(c.formals.iter().map(|f| &f.name)).map(|n| n.text.clone()));
    }
    out
}

/// The language's own words that a document of the library names something of its own by as well:
/// members and directions, what a beam and a material are stated by, a few words and functions.
const LANGUAGE: &[&str] = &[
    "a", "axes", "axis", "b", "bottom", "center", "d", "dir", "down", "end", "faces", "left", "n",
    "normal", "o", "origin", "p1", "p2", "r", "right", "side", "start", "t", "top", "u", "up", "v",
    "x", "y", "z", "A", "Iy", "Iz", "J", "Sy", "Sz", "E", "nu", "rho", "yield", "floor", "over",
    "radius", "profile", "lengthwise", "lag",
];

/// The words of a text, its comments left out.
fn words(text: &str) -> impl Iterator<Item = String> + '_ {
    text.lines().map(|l| l.split("//").next().unwrap_or_default())
        .flat_map(|l| l.split(|c: char| !(c.is_alphanumeric() || c == '_'))).map(str::to_string)
}

/// **A name means what it names, and nothing else** (#1580): every name a document gives,
/// written as another nobody uses and sorting the other way about, draws the same drawing.  A name
/// that a module the document reads writes too is left, since it may be the module's, and so is a
/// module's own, which is its file's.
fn renamed(name: &str, prog: &Program, e: &Elaborated) -> Option<String> {
    let kept: BTreeSet<String> = prog.modules.iter()
        .flat_map(|m| words(&m.text).chain(words(&m.name)))
        .chain(LANGUAGE.iter().map(|w| w.to_string())).collect();
    let names: Vec<String> = given(prog).into_iter().filter(|n| !kept.contains(n)).collect();
    let spelt: BTreeMap<String, String> = names.iter().rev().enumerate()
        .map(|(k, n)| (n.clone(), format!("zq{k:04}"))).collect();
    // (a comment is no name's place, but nor is it read)
    match read_as(name, &respelt(prog.text(), &spelt)) {
        Err(why) => Some(format!("{why}, renamed")),
        Ok(other) => differ_in_order(name, e, &other, &spelt).map(|why| format!("{why}, renamed")),
    }
}

/// **A definition may stand anywhere in its file** (P2): the document's components, words,
/// interfaces and `use` lines written after everything else and the other way up.
fn definitions_moved(name: &str, prog: &Program, e: &Elaborated) -> Option<String> {
    let text = prog.text();
    let mut spans: Vec<Span> = prog.uses.iter().map(|u| u.span)
        .chain(prog.words.iter().filter(|w| w.module.is_none()).map(|w| w.span))
        .chain(prog.interfaces.iter().filter(|i| i.module.is_none()).map(|i| i.span))
        .chain(prog.components.iter().filter(|c| c.module.is_none() && c.name.is_some())
            .map(|c| c.span)).collect();
    spans.sort_by_key(|s| s.lo);
    let moved: Vec<&str> = spans.iter().rev().map(|s| s.slice(text)).collect();
    let rest = edited(text, spans.iter().map(|&s| (s, String::new())).collect());
    match read_as(name, &format!("{rest}\n{}\n", moved.join("\n"))) {
        Err(why) => Some(format!("{why}, its definitions moved")),
        Ok(other) => differ_in_order(name, e, &other, &BTreeMap::new())
            .map(|why| format!("{why}, its definitions moved")),
    }
}

/// The text of each statement the printer writes, over the statement it was read from: those a
/// line of their own says, and that hold no other in place.
fn printed(prog: &Program) -> Vec<(Span, String)> {
    fn body(source: &str, of: &[Stmt], out: &mut Vec<(Span, String)>) {
        let held: BTreeSet<_> = of.iter().filter_map(|st| match st.chained {
            Chained::InPlace(host) => Some(host),
            _ => None,
        }).collect();
        for st in of {
            if let StmtKind::Block(b) = &st.kind {
                body(source, &b.body, out);
                continue;
            }
            let over = |o: &Stmt| o.id != st.id && o.span.lo < st.span.hi && st.span.lo < o.span.hi;
            if st.chained != Chained::No || held.contains(&st.id) || of.iter().any(over) {
                continue;
            }
            let mut text = String::new();
            if syntax::write_stmt_to(&mut text, &st.kind).is_ok() {
                // (a link's brackets are its place in the line, no part of what it says)
                let linked = source.get(st.span.lo as usize..).is_some_and(|t| t.starts_with('('))
                    && matches!(st.kind, StmtKind::Decl(_));
                out.push((st.span, if linked { format!("({text})") } else { text }));
            }
        }
    }
    let mut out = Vec::new();
    for c in prog.components.iter().filter(|c| c.module.is_none()) {
        body(prog.text(), &c.body, &mut out);
    }
    out
}

/// **A statement printed is the statement**: each the printer writes, written over the text it was
/// read from, says and draws the same.
fn printed_over(name: &str, prog: &Program, e: &Elaborated) -> Option<String> {
    match read_as(name, &edited(prog.text(), printed(prog))) {
        Err(why) => Some(format!("{why}, printed")),
        Ok(other) => differ_in_order(name, e, &other, &BTreeMap::new())
            .map(|why| format!("{why}, printed")),
    }
}

#[test]
fn a_document_draws_the_same_under_other_names() {
    held_of(sampled, renamed);
}

#[test]
fn a_definition_may_stand_anywhere() {
    held_of(sampled, definitions_moved);
}

#[test]
fn a_document_printed_is_the_document() {
    held_of(sampled, printed_over);
}

#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, minutes: every document")]
fn every_document_draws_the_same_under_other_names() {
    held_of(|_, _| true, renamed);
}

#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, minutes: every document")]
fn a_definition_may_stand_anywhere_in_every_document() {
    held_of(|_, _| true, definitions_moved);
}

#[test]
#[cfg_attr(not(feature = "slow"), ignore = "slow tier, minutes: every document")]
fn every_document_printed_is_the_document() {
    held_of(|_, _| true, printed_over);
}
