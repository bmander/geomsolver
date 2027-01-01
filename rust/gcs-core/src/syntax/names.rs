//! Name, reference, and numeric source spellings.

use super::{DeclName, Name, Ref, Seg, Span};
use crate::model::{kind_initial, EntKind, EntRef};

/// What the language calls an entity: the first letter of its kind and its index — `p0`, `l1`,
/// `c0`, `a2`, `s0`, `e0`.  The six initials are distinct, which is the whole of why this works.
///
/// Lowercase, unlike `model::entity_name`'s `P0`: that one labels a thing on a drawing, this one is
/// an identifier in a program, and the two are read in different places.
pub fn entity_name(e: EntRef) -> String {
    format!("{}{}", kind_initial(e.kind), e.idx)
}

/// How a message spells a declaration whose name is optional: the name where the source wrote
/// one, and the bare kind where it did not.  Both the parser's errors and the elaborator's
/// diagnostics ask, so an anonymous declaration is described one way and never by its key —
/// `written`, not `shown`, because a block copy's prefixed name is no better in a message than
/// the bare kind and used to be refused here by the same character test the printer ran.
pub(crate) fn decl_head(kind: EntKind, name: &DeclName) -> String {
    match name.written() {
        Some(n) => format!("{} := {}", n.text, kind.as_str()),
        None => kind.as_str().to_string(),
    }
}

/// Internal resolution keys contain `#`, which identifiers cannot contain.
/// Use `DeclName` when available to distinguish copies from anonymous declarations.
pub fn hidden(name: &str) -> bool {
    name.contains('#')
}

/// A reference respelled under another root — `s.p1` becomes `next.s.p1` — the spelling of a
/// name that crosses a block's copy seam, written here and read by the flattener's weld so the
/// two cannot come to address the seam differently.
pub(crate) fn under_root(root: &str, r: &Ref, span: Span) -> Ref {
    let mut path = vec![Seg::Field(r.root.clone())];
    path.extend(r.path.iter().cloned());
    Ref { root: Name { text: root.to_string(), span }, path, span }
}

/// Where an entity kind stands in phase 2's build order: per kind in `EntKind` declaration
/// order (`primitives()` order), then in statement order.  The kind half of `builds_first`,
/// shared with the flattener's weld so the two cannot come to order one pair differently.
pub(crate) fn build_rank(k: EntKind) -> usize {
    k as usize
}

/// Whether two references name the same thing — the comparison the two sides of a joint are
/// held to.  Not `==`: a `Ref` carries the span it was written at, so the same name written in
/// two places is two unequal values.
pub(super) fn refs_eq(a: &Ref, b: &Ref) -> bool {
    a.root.text == b.root.text
        && a.path.len() == b.path.len()
        && a.path.iter().zip(&b.path).all(|(x, y)| match (x, y) {
            (Seg::Field(f), Seg::Field(g)) => f.text == g.text,
            (Seg::Index(i), Seg::Index(j)) => i == j,
            (Seg::Opposite, Seg::Opposite) => true,
            _ => false,
        })
}

pub(super) fn write_ref(out: &mut String, r: &Ref) {
    // a set's or a face's surface is its boundary (#783): `S.surface` as `boundary(S)`
    if let Some(of) = r.surface_of() {
        out.push_str("boundary(");
        write_ref(out, &of);
        out.push(')');
        return;
    }
    // an opposite's sign is written before it (#1897)
    if r.is_opposite() {
        out.push('-');
    }
    out.push_str(&r.root.text);
    for seg in &r.path {
        match seg {
            // (its sign is written, by whichever form it stands in)
            s if s.is_opposite() => {}
            Seg::Opposite => {}
            Seg::Field(f) => {
                out.push('.');
                out.push_str(&f.text);
            }
            Seg::Index(t) => out.push_str(&format!("[{t}]")),
            Seg::Faces(name, _) => *out = name.clone(),
            Seg::Member(m) => {
                out.push('.');
                out.push_str(m.word());
            }
        }
    }
}

/// A reference as written, for a message about it — and for a writeback that has to spell a
/// reference the source never wrote (a chain-minted `l1.p2`).
pub(crate) fn ref_text(r: &Ref) -> String {
    let mut s = String::new();
    write_ref(&mut s, r);
    s
}

/// **A name a text reads**, as the lexer sees it: `std.front` is one use of two parts, each with
/// where it stands.  What `name_uses` hands back.
#[derive(Clone, Debug, PartialEq)]
pub struct NameUse {
    /// The dotted parts as written, `std` then `front`, each at its span.
    pub parts: Vec<(String, Span)>,
    /// Whether a `(` follows: a call, `std.shapes.Polygon(…)`, which names no entity.
    pub called: bool,
}

/// Every name a text reads, in order: an identifier and the fields dotted after it.  Not a field
/// (one after a `.`), a label (one before a `:`), the name a `:=` defines, nor a unit (one
/// standing against the number before it).  Lexical, so it asks nothing of what the names
/// are: a keyword or a relation word comes back too, and a caller matching against names it
/// knows is what makes the answer mean anything.  Spans are offsets into `text`.  What
/// `edit::make_component` reads both the statements it moves and the ones it leaves with.
pub fn name_uses(text: &str) -> Vec<NameUse> {
    use super::lexer::{lex, Tok};
    let toks = lex(text).0.toks;
    let ident = |k: usize| match toks.get(k) {
        // a shorthand is read as its word (`@` is `coincident`), and is no name either way
        Some((Tok::Ident(s), at)) if at.len() as usize == s.len() => Some((s.clone(), *at)),
        _ => None,
    };
    let mut out = Vec::new();
    let mut k = 0;
    while k < toks.len() {
        let Some(first) = ident(k) else {
            k += 1;
            continue;
        };
        let field = k > 0 && toks[k - 1].0 == Tok::P('.');
        let unit = k > 0 && matches!(toks[k - 1], (Tok::Num(_), at) if at.hi == first.1.lo);
        let mut parts = vec![first];
        k += 1;
        while toks.get(k).is_some_and(|t| t.0 == Tok::P('.')) {
            match ident(k + 1) {
                Some(part) => {
                    parts.push(part);
                    k += 2;
                }
                None => break,
            }
        }
        let next = toks.get(k).map(|t| &t.0);
        if field || unit || matches!(next, Some(Tok::P(':')) | Some(Tok::Define)) {
            continue;
        }
        out.push(NameUse { parts, called: next == Some(&Tok::P('(')) });
    }
    out
}

/// Every name a text binds but as a formal: before a `:=`, a block's or a trace's running number
/// (after `as`, `over` or `some`), a set's point (before a `|`).  Lexical, as `name_uses` is.
pub(crate) fn names_bound(text: &str) -> std::collections::BTreeSet<String> {
    use super::lexer::{lex, Tok};
    let toks = lex(text).0.toks;
    let after = |k: usize| k > 0 && matches!(&toks[k - 1].0, Tok::Ident(w)
                                             if matches!(w.as_str(), "as" | "over" | "some"));
    toks.iter().enumerate().filter_map(|(k, (t, _))| match t {
        Tok::Ident(s) if after(k)
            || matches!(toks.get(k + 1), Some((Tok::Define | Tok::P('|'), _))) => {
            Some(s.clone())
        }
        _ => None,
    }).collect()
}

/// A stretch of a text that may be one expression (`slots`).
pub(crate) struct Slot {
    pub at: Span,
    /// The word its bracket is written after: `angle` of `angle(30)`.
    pub word: Option<String>,
    /// Whether a number is written in it.
    pub number: bool,
}

/// Each stretch of a text that may be one expression, an outer one before those within it: what
/// a `:=` gives, and what stands between a bracket or a comma and the next, past a label, a type
/// or a comparison.  Whether it is one is `expr`'s to say.
pub(crate) fn slots(text: &str) -> Vec<Slot> {
    use super::lexer::{lex, Tok};
    let toks = lex(text).0.toks;
    let mut out = Vec::new();
    // where each open stretch began, and the word its bracket is after
    let mut open: Vec<(usize, Option<String>)> = Vec::new();
    let mut given: Option<(usize, usize)> = None;
    let mut close = |from: usize, to: usize, word: Option<String>| {
        let held = &toks[from..to];
        let (Some(a), Some(b)) = (held.first(), held.last()) else { return };
        out.push(Slot { at: Span::new(a.1.lo as usize, b.1.hi as usize), word,
                        number: held.iter().any(|t| matches!(t.0, Tok::Num(_))) });
    };
    for (k, (t, _)) in toks.iter().enumerate() {
        match t {
            Tok::P('(' | '[' | '{') => {
                let word = match k.checked_sub(1).map(|j| &toks[j].0) {
                    Some(Tok::Ident(w)) => Some(w.to_string()),
                    _ => None,
                };
                open.push((k + 1, word));
            }
            Tok::P(')' | ']' | '}') => {
                if let Some((from, word)) = open.pop() {
                    close(from, k, word);
                }
            }
            Tok::P(',') => {
                if let Some((from, word)) = open.last_mut() {
                    close(std::mem::replace(from, k + 1), k, word.clone());
                }
            }
            Tok::P(':' | '<' | '>' | '=') | Tok::EqEq => {
                if let Some((from, _)) = open.last_mut() {
                    *from = k + 1;
                }
            }
            Tok::Define => given = Some((k + 1, open.len())),
            Tok::Nl => {
                if let Some((from, _)) = given.take_if(|(_, depth)| *depth == open.len()) {
                    close(from, k, None);
                }
            }
            _ => {}
        }
    }
    if let Some((from, _)) = given {
        close(from, toks.len(), None);
    }
    out.sort_by_key(|s| (s.at.lo, std::cmp::Reverse(s.at.hi)));
    out
}
