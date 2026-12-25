//! **Whether a solid is a part or a cutter, where the document leaves it to its use** (W208,
//! #1056).
//!
//! What is made is what nothing else is made of (`overview::objects`), so a solid another is cut by
//! is a tool and no part, and one nothing uses is a part.  That is right wherever the document
//! means it, and says nothing where it does not: a cutter left unused is exported, and a part that
//! came to notch another is not.  Each reading here is of a document that says both of one thing,
//! never of a solid merely unused or merely cut with.
use super::{Code, Diag, Elaborated};
use crate::ir::PathStep;
use crate::model::{objects, EntRef, Sketch, SolidDef};
use crate::vocab::BodyWord;
use std::collections::BTreeMap;

/// The statement that makes a solid a tool: the solid it cuts with, or keeps within, and which.
type Cut = (usize, BodyWord, usize);

/// Every solid that is only a tool: each thing made of it a body it cuts or bounds, or another
/// tool (`seat := solid(trim)`, `seat cut wall`), with the first statement that makes it one.  A
/// `construction` solid is one said, and in none.
fn tools(sk: &Sketch) -> Vec<Option<Cut>> {
    let mut readers: Vec<Vec<(usize, Option<BodyWord>)>> = vec![Vec::new(); sk.solids.len()];
    for (i, s) in sk.solids.iter().enumerate() {
        match &s.def {
            // a copy stands beside its source, which is a part or not by what else uses it
            SolidDef::Placed { .. } | SolidDef::Mirrored { .. } => {}
            SolidDef::Body { stock, on, through, bound } => {
                let into = std::iter::once(stock).chain(on).map(|&o| (o, None));
                let cut = through.iter().map(|&o| (o, Some(BodyWord::Cut)));
                let kept = bound.iter().map(|&o| (o, Some(BodyWord::Common)));
                for (o, word) in into.chain(cut).chain(kept) {
                    readers[o as usize].push((i, word));
                }
            }
            _ => s.operands().iter().for_each(|&o| readers[o as usize].push((i, None))),
        }
    }
    // a solid is made of ones the elaborator has refused a cycle among, so each walk ends
    fn tool(sk: &Sketch, readers: &[Vec<(usize, Option<BodyWord>)>], i: usize,
            seen: &mut Vec<Option<Option<Cut>>>) -> Option<Cut> {
        if let Some(found) = seen[i] {
            return found;
        }
        let said = sk.roles_of(EntRef::solid(i)).construction;
        let mut found = None;
        for &(body, word) in readers[i].iter().filter(|_| !said) {
            let by = match word {
                Some(word) => Some((i, word, body)),
                None => tool(sk, readers, body, seen),
            };
            if by.is_none() {
                found = None;
                break;
            }
            found = found.or(by);
        }
        seen[i] = Some(found);
        found
    }
    let mut seen = vec![None; sk.solids.len()];
    (0..sk.solids.len()).map(|i| tool(sk, &readers, i, &mut seen)).collect()
}

/// **W208: a solid the document says is a part, and uses only as a tool**, at the statement that
/// makes it, once:
///
/// * made `of` a material, which a cutter has none of;
/// * one of a block's copies, others of which are parts: the copy its cut left out, or the one
///   that came to cut something;
/// * a worked solid (a body with material taken or added) of an instance drawn beside another of
///   its definition that is a part.  A definition of a bare shape is a rod in one place and a bore
///   in another, and a gear is a part here and, inside the definition of a ring, its shaper: neither
///   says anything of the other.
///
/// Advisory: asked by `--lint` alone.  A leftover cutter with no copy to tell it by shares material
/// with what it was to cut, which is `--interference`'s to find: it takes building both.
pub fn cutters(e: &Elaborated, sk: &Sketch) -> Vec<Diag> {
    let tools = tools(sk);
    let parts = objects(sk);
    let site = |i: usize| e.map.site_of(EntRef::solid(i));
    // the statement a solid is made by, and the instances it is within, whichever copy
    let within = |i: usize| site(i).map(|s| {
        let path: Vec<(u32, bool)> = s.path.0.iter().map(|step| match step {
            PathStep::Instance(id) => (id.0, false),
            PathStep::Copy { block, .. } => (block.0, true),
        }).collect();
        (s.stmt.0, path)
    });
    // where the instance that made it is drawn: the path but for its last step
    let beside = |(stmt, mut path): (u32, Vec<(u32, bool)>)| path.pop().map(|_| (stmt, path));
    let (mut copies, mut made) = (BTreeMap::new(), BTreeMap::new());
    for &i in &parts {
        if let Some(at) = within(i) {
            if let Some(level) = beside(at.clone()) {
                made.entry(level).or_insert(i);
            }
            copies.entry(at).or_insert(i);
        }
    }
    let worked = |i: usize| match &sk.solids[i].def {
        SolidDef::Body { on, through, bound, .. } => on.len() + through.len() + bound.len() > 0,
        _ => false,
    };
    let name = |i: usize| sk.solid_name(i);
    let mut out = Vec::new();
    let mut said = std::collections::BTreeSet::new();
    for (i, cut) in tools.iter().enumerate() {
        let (Some((t, word, body)), Some(site), Some(at)) = (*cut, site(i), within(i)) else {
            continue;
        };
        let by = format!("`{} {} {}`", name(t), word.as_str(), name(body));
        let sibling = copies.get(&at).or_else(|| {
            beside(at.clone()).filter(|_| worked(i)).and_then(|level| made.get(&level))
        });
        let message = if let Some(m) = &sk.solids[i].material {
            format!("`{}` is made of `{m}`, as a part is, and is no part: {by} makes it a tool, \
                     which no export writes.  Where it is a part, cut with a `construction` solid \
                     of its shape; where it is a tool, leave its material out", name(i))
        } else if let Some(&p) = sibling {
            format!("`{}` is a part and `{}`, made by the same statement, is not: {by} makes it a \
                     tool, which no export writes.  Where both are parts, cut with a \
                     `construction` solid of its shape; where both are tools, make them \
                     `construction`", name(p), name(i))
        } else {
            continue;
        };
        if said.insert(at.0) {
            out.push(Diag::new(Code::W208, site.span, Some(site.stmt), message));
        }
    }
    crate::modules::localize(&e.program, &mut out);
    out
}
