//! **What a path past a solid names** (#1876, #1892): a face, a group or a set of them, or a body
//! the solid is made of — said where a name, a `cut` or a `solid(…)` was given one and reads none.

use super::super::public_path;
use super::super::resolve::Resolver;
use super::super::{Code, Diag};
use crate::flatten::{copy, InstanceInfo, FACES};
use crate::ir::{Kid, PathStep, Operation as StmtKind, Statement as Stmt};
use crate::model::{EntKind, Sketch, SolidDef};
use crate::syntax::{ref_text, BodyWord, Program, Ref, Seg};

/// What a path past a solid names, read off the solid's definitions (`face_paths`).
pub(in crate::program) enum Past {
    /// Neither a face nor a body.
    Nothing,
    Face,
    /// The faces a path short of one names: every copy of one, or a round's.
    Faces,
    /// `X.faces`.
    Set,
    /// A body among those the solid is made of.
    Body(usize),
}

impl Past {
    pub(in crate::program) fn of(sk: &Sketch, solid: usize, path: &[String]) -> Past {
        let faces = crate::solid::faces::face_paths(sk, solid);
        let count = |path: &[String]| faces.iter().filter(|f| f.listed_by(path, "")).count();
        // (a face listed as `faces` is itself)
        if let Some((last, short)) = path.split_last() {
            if last == FACES && count(path) == 0 {
                return if count(short) == 0 { Past::Nothing } else { Past::Set };
            }
        }
        match (count(path), crate::solid::body_reached(sk, solid, path)) {
            (0, _) => Past::Nothing,
            (_, Some(body)) => Past::Body(body),
            (1, None) => Past::Face,
            _ => Past::Faces,
        }
    }

    /// It, as a sentence says it.
    pub(in crate::program) fn a(&self) -> &'static str {
        match self {
            Past::Nothing => "nothing",
            Past::Face => "a face",
            Past::Faces => "a group of faces",
            Past::Set => "a set of faces",
            Past::Body(_) => "a body reached through another",
        }
    }
}

/// A body read by a path past a solid, which only a face is: the solid, the path, and the word
/// reading it with the other body it joins, where it is a body's.
struct Read<'r> {
    r: &'r Ref,
    word: Option<(BodyWord, &'r Ref, bool)>,
}

/// **A body read by a path past another** (#1892), `bore cut part.block`: what `body_operands` and
/// `build_solid` refused as a solid's part is said by what the path names and what to write — the
/// body's own name, where the statement can read it, or the solid the path is past.
pub(super) fn bodies_past(doc: &Program, sk: &Sketch, res: &Resolver, body: &[&Stmt],
                          instances: &[InstanceInfo], diags: &mut Vec<Diag>) {
    let refused = format!("{} has no parts", EntKind::Solid.a());
    if !diags.iter().any(|d| d.message == refused) {
        return;
    }
    for st in body {
        let (code, at, reads): (_, _, Vec<Read>) = match &st.kind {
            StmtKind::SolidRel(r) => (Code::E080, Some(r.span), vec![
                Read { r: &r.what, word: Some((r.word, &r.body, true)) },
                Read { r: &r.body, word: Some((r.word, &r.what, false)) },
            ]),
            StmtKind::Decl(d) if d.kind == EntKind::Solid => (Code::E101, None,
                d.children.iter().flatten().filter_map(|k| match k {
                    Kid::Ref(r) => Some(Read { r, word: None }),
                    _ => None,
                }).collect()),
            _ => continue,
        };
        for read in reads {
            let at = at.unwrap_or(read.r.span);
            let of = |d: &Diag| d.code == code && d.span == at && d.message == refused;
            let Some(first) = diags.iter().position(of) else { continue };
            let within = enclosing(st, instances).map(|i| i.comp);
            if let Some(m) = why_past(doc, sk, res, &read, &scopes(st, instances), within) {
                // (once, however many copies of a block or instances say it)
                diags[first].message = m;
                diags.retain(|d| !of(d));
            }
        }
    }
}

/// The innermost instance `st` stands in, where it stands in one.
fn enclosing<'i>(st: &Stmt, instances: &'i [InstanceInfo]) -> Option<&'i InstanceInfo> {
    instances.iter().filter(|i| !i.path.is_empty() && st.path.starts_with(&i.path))
        .max_by_key(|i| i.path.len())
}

/// What the names `st` reads as they stand start with, innermost first: each copy of a block it
/// stands in, then the innermost instance, or nothing at the document's root.
fn scopes(st: &Stmt, instances: &[InstanceInfo]) -> Vec<String> {
    let within = enclosing(st, instances);
    let mut out = vec![within.map_or(String::new(), |i| i.prefix.clone())];
    for step in &st.path[within.map_or(0, |i| i.path.len())..] {
        if let PathStep::Copy { block, index } = step {
            out.push(format!("{}{}", out[out.len() - 1], copy(block.0, *index)));
        }
    }
    out.reverse();
    out
}

/// What is wrong with `read`, in a statement that reads the names in `scopes` — `None` where it is
/// no path past a solid.
fn why_past(doc: &Program, sk: &Sketch, res: &Resolver, read: &Read, scopes: &[String],
            within: Option<usize>) -> Option<String> {
    let solid = |r: &Ref| res.lookup(r).filter(|e| e.kind == EntKind::Solid && e.i() < sk.solids.len());
    let whole = solid(read.r)?.i();
    let path: Vec<String> = read.r.path.iter().map(|s| match s {
        Seg::Field(f) => Some(f.text.clone()),
        _ => None,
    }).collect::<Option<_>>().filter(|p: &Vec<String>| !p.is_empty())?;
    let past = Past::of(sk, whole, &path);
    // as the statement writes it: the solid, and what is past it — less where a formal was given
    // the path whole
    let written = doc.span_text(read.r.span).map_or_else(|| ref_text(read.r), str::to_string);
    let split = split_last(&written, path.len());
    // what either could be written in its place, and be a body the other may be joined to
    let other = read.word.and_then(|(_, o, _)| solid(o).filter(|_| o.path.is_empty()));
    let joins = |i: usize| match (read.word, other) {
        (Some((_, _, tool)), o) => {
            let apart = |o: usize| i != o && !crate::solid::reaches(sk, i as u32, o as u32)
                && !crate::solid::reaches(sk, o as u32, i as u32);
            // (a given body is never extended: `never_extended`)
            (tool || !matches!(sk.solids[i].def, SolidDef::Given(..))) && o.map_or(true, |o| apart(o.i()))
        }
        _ => true,
    };
    let own = match past {
        Past::Body(b) => {
            let abs = &sk.solids[b].name;
            // (one its instance's component does not give is read in its own body alone)
            let own = scopes.iter().find_map(|s| abs.strip_prefix(s.as_str())).map(public_path)
                .filter(|own| crate::flatten::why_not_given(doc, within, own).is_none());
            Some((b, own.map(|own| match split {
                Some((_, tail)) if own == path.join(".") => tail.to_string(),
                _ => own,
            })))
        }
        _ => None,
    };
    let through = split.map(|(whole, _)| whole).filter(|_| joins(whole));
    let of = match past {
        Past::Nothing => "",
        Past::Body(_) => ", the body it is reached through",
        _ => ", the body it is of",
    };
    let mut write = Vec::new();
    match &own {
        Some((b, Some(own))) if joins(*b) => write.push(format!("write `{own}`")),
        // a component is closed over what it is given
        Some((b, None)) if joins(*b) && scopes.last().is_some_and(|s| !s.is_empty()) => {
            write.push("hand the component that body itself as an argument".to_string());
        }
        _ => {}
    }
    write.extend(through.map(|w| match write.first() {
        Some(own) if own.starts_with("write") => format!("`{w}`{of}"),
        _ => format!("write `{w}`{of}"),
    }));
    let word = read.word.map_or("solid(…)", |(w, ..)| w.as_str());
    let fix = if write.is_empty() { String::new() } else { format!(": {}", write.join(", or ")) };
    let what = match past {
        Past::Nothing => "names neither a face nor a body".to_string(),
        _ => format!("is {}", past.a()),
    };
    Some(format!("`{written}` {what}, and `{word}` reads a body by its own name{fix}"))
}

/// `text`, a reference as written, parted before its last `n` steps — `None` where it has no more.
fn split_last(text: &str, n: usize) -> Option<(&str, &str)> {
    let mut depth = 0i32;
    let dots: Vec<usize> = text.char_indices().filter_map(|(i, c)| {
        depth += match c { '[' | '(' => 1, ']' | ')' => -1, _ => 0 };
        (c == '.' && depth == 0).then_some(i)
    }).collect();
    let at = *dots.get(dots.len().checked_sub(n)?)?;
    Some((&text[..at], &text[at + 1..]))
}
