//! **What is made of a tool with no end has none either** (#1966): a prism through everything, a
//! roll through everything and a set its terms do not close are ended by the bodies they cut or are
//! kept with, for those bodies alone (`document::ends`).  How far such a tool is run is the
//! evaluator's, to reach past what it cuts, and nothing of the drawing's: no copy, body,
//! measurement, claim or file is made of it.
//!
//! Two questions, apart.  Whether a solid has an end of its own (`why`), which whatever would take
//! it for a solid asks first; and whether anything ends one that has not (`unended`), a copy or a
//! body that nothing does being refused where it is declared, as the tool itself is
//! (`defined::unended`).
use super::defined::{self, Ends, Unsolved};
use super::document::material;
use super::*;
use std::collections::BTreeSet;

/// What solid `i` is made of, down through copies, stocks and what is in union with them.
fn made_of(sk: &Sketch, i: usize) -> Vec<usize> {
    let (mut out, mut seen, mut pending) = (Vec::new(), BTreeSet::new(), vec![i]);
    while let Some(j) = pending.pop() {
        let Some(s) = sk.solids.get(j).filter(|_| seen.insert(j)) else { continue };
        let from = pending.len();
        pending.extend(material(&s.def).map(|o| o as usize));
        match pending.len() == from {
            true => out.push(j),
            false => pending[from..].reverse(),
        }
    }
    out
}

/// The tool with no end that solid `i` is, or is made of, where that leaves it with none: what it
/// is kept within may have one (`defined::ends_itself`).
fn tool(sk: &Sketch, i: usize) -> Option<usize> {
    let of = made_of(sk, i).into_iter().find(|&t| super::document::ends_nowhere(sk, t))?;
    (!defined::ends_itself(sk, i as u32)).then_some(of)
}

/// Whether solid `i` has no end of its own, whatever it cuts.
pub fn is(sk: &Sketch, i: usize) -> bool { tool(sk, i).is_some() }

/// **Why solid `i` is no solid to build, measure, claim of or write**, where it has no end of its
/// own.
pub fn why(sk: &Sketch, i: usize) -> Option<String> { tool(sk, i).map(|t| said(sk, i, t)) }

/// `why`, as a refusal.
pub fn held(sk: &Sketch, i: usize) -> Result<(), String> { why(sk, i).map_or(Ok(()), Err) }

fn said(sk: &Sketch, i: usize, tool: usize) -> String {
    let (name, of) = (sk.solid_name(i), sk.solid_name(tool));
    let (what, bound) = match sk.solids[tool].def {
        SolidDef::Through { .. } => ("a prism through everything", "by two ordinates"),
        SolidDef::Swept { .. } => ("what a body occupies under a motion at any roll",
                                   "by its roll, `some t in (a, b)`"),
        _ => ("a set with no end of its own", "all round"),
    };
    match name == of {
        true => format!("`{name}` has no end: it is {what}, and what a tool cuts ends the cut, not the tool, \
            so bound it {bound}"),
        false => format!("`{name}` has no end: it is made of `{of}`, {what}, and what a tool cuts ends the cut, \
            not the tool, so keep `{name}` within what has an end, or bound `{of}` {bound}"),
    }
}

/// **The copies and bodies made of a tool with no end that nothing ends** (#1966): one cut from no
/// body that has an end, nor kept with one, nor material of a body or a copy that is ended, each
/// with why. Only the innermost, as what is made of it follows; none of a tool refused itself, nor
/// made of itself.  Asked before the drawing is solved, so what the solve may still close is left
/// to it (`unended_as_it_stands`).
pub fn unended(sk: &Sketch) -> Vec<(usize, String)> { left(sk, Unsolved::Ended) }

/// `unended` of the drawing as it stands.
pub fn unended_as_it_stands(sk: &Sketch) -> Vec<(usize, String)> { left(sk, Unsolved::No) }

fn left(sk: &Sketch, unsolved: Unsolved) -> Vec<(usize, String)> {
    let through = |t: usize| defined::through(sk, t);
    let ended = |i: u32, every| Ends { sk, unsolved, none: &through, every }.at(i, &[]);
    let refused = |t: usize| match &sk.solids[t].def {
        SolidDef::Empty => true,
        SolidDef::Region { terms, .. } => defined::open(sk, terms) && !defined::kept_endless(sk, t),
        _ => unsolved == Unsolved::No && defined::open_as_it_stands(sk, t).is_some(),
    };
    let mut left: BTreeMap<usize, usize> = (0..sk.solids.len()).filter_map(|i| {
        material(&sk.solids[i].def).next()?;
        let of = made_of(sk, i);
        let tool = of.iter().copied().find(|&t| super::document::ends_nowhere(sk, t))?;
        // (one made of itself, or of a tool that is, is refused as that, `unmakeable`)
        let circular = |j: usize| super::reaches(sk, j as u32, j as u32);
        (!of.into_iter().any(refused) && !ended(i as u32, true) && !circular(i) && !circular(tool))
            .then_some((i, tool))
    }).collect();
    let all: BTreeSet<usize> = left.keys().copied().collect();
    if all.is_empty() { return Vec::new() }
    // what each is material of, and the bodies it is a tool of
    let uses: BTreeMap<usize, (Vec<usize>, Vec<u32>)> = all.iter().map(|&i| {
        let holds = |s: &crate::model::SolidE| material(&s.def).any(|o| o as usize == i);
        let of = sk.solids.iter().enumerate().filter(|(_, s)| holds(s)).map(|(p, _)| p).collect();
        (i, (of, super::applied_to(sk, i)))
    }).collect();
    loop {
        // (one ended by a body, or as part of one, may be what ends the next)
        let now = |p: usize| all.contains(&p) && !left.contains_key(&p);
        let done: Vec<usize> = left.keys().copied().filter(|i| {
            let (of, applied) = &uses[i];
            applied.iter().any(|&b| now(b as usize) || ended(b, false))
                || of.iter().any(|&p| now(p) || !all.contains(&p) && ended(p as u32, true))
        }).collect();
        if done.is_empty() { break }
        left.retain(|i, _| !done.contains(i));
    }
    left.iter().filter(|(&i, _)| {
        let (mut pending, mut seen) = (vec![i], BTreeSet::new());
        while let Some(j) = pending.pop() {
            for m in material(&sk.solids[j].def).map(|m| m as usize) {
                if left.contains_key(&m) && m != i { return false }
                if seen.insert(m) { pending.push(m); }
            }
        }
        true
    }).map(|(&i, &t)| (i, said(sk, i, t))).collect()
}

/// **Why what solid `i` reads of another is not there to read**: a sweep of a solid with no end of
/// its own, or a region over the whole of one, or over an end of a prism through everything.  The
/// rounds of a tool are its own, and read its sides.
pub(super) fn reads(sk: &Sketch, i: usize) -> Result<(), String> {
    let of = |s: usize| why(sk, s).map_or(Ok(()), |why| Err(format!("`{}`: {why}", sk.solids[i].name)));
    match &sk.solids[i].def {
        SolidDef::Swept { source, .. } => of(*source as usize),
        SolidDef::Region { terms, .. } => {
            for f in terms.iter().flat_map(|t| t.shape.faces()) {
                let s = f.solid as usize;
                if !is(sk, s) { continue }
                if f.path.is_whole() { of(s)? }
                if names_an_end(sk, s, f.path.paths()) {
                    // (each piece of a round says the same, of the tool)
                    return Err(format!("`{}` has no end, so it has no `near` or `far` to read: bound the prism \
                        through everything by two ordinates", sk.solid_name(s)));
                }
            }
            Ok(())
        }
        _ => Ok(()),
    }
}

/// Whether one of `paths` from solid `s` is an end of a prism through everything it is made of.
fn names_an_end(sk: &Sketch, s: usize, paths: &[Vec<String>]) -> bool {
    let capped = |p: &&Vec<String>| p.last().is_some_and(|l| l == "near" || l == "far");
    if !paths.iter().any(|p| capped(&p)) { return false }
    super::document::operand_primitives(sk, s).into_values().any(|(route, t)| {
        matches!(sk.solids[t as usize].def, SolidDef::Through { .. }) && paths.iter().filter(capped).any(|p| {
            let past = match route.is_empty() { true => Some(&p[..]), false => route_past(&route, p) };
            past.is_some_and(|rest| rest.len() == 1)
        })
    })
}
