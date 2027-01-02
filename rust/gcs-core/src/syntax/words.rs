//! Shared keyword and operator lookahead rules.

use super::lexer::{ident_char, ident_start, Tok};
use super::Span;
use std::collections::BTreeMap;
use crate::constraints::{call_word, is_operator, CKind, Fixity};
use crate::model::EntKind;

/// The words that open a statement of their own: none names a thing.
pub(super) const OPENERS: [&str; 18] = [
    "preview",
    "scenario",
    "claim",
    "initially",
    "rate",
    "component",
    "interface",
    "unit",
    "style",
    "branch",
    "repeat",
    "cycle",
    "ring",
    "when",
    "use",
    "view",
    "section",
    "dimensions",
];

pub(super) const BLOCKS: [&str; 4] = ["repeat", "cycle", "ring", "when"];

/// **A block's word opening its block** (#598), not standing as a name.  A document may define a
/// block's word (`ring := Disc(r: 5mm)`), and a statement that starts with it then reads it as
/// that name where what follows is a field of it (`ring.rim.center coincident hub`), its
/// definition, or a relation word with no brace opened on the line (`ring coincident hub`) —
/// none of which a block's header begins with, a header being a count, a condition or a walk
/// that runs on its line to the `{`.
pub(super) fn opens_block(toks: &[(Tok, Span)], at: usize) -> bool {
    if !matches!(toks.get(at), Some((Tok::Ident(w), _)) if BLOCKS.contains(&w.as_str())) {
        return false;
    }
    match toks.get(at + 1).map(|(t, _)| t) {
        Some(Tok::P('.')) | Some(Tok::Define) => false,
        Some(Tok::Ident(n)) if is_operator(n) => toks[at + 1..]
            .iter()
            .take_while(|(t, _)| *t != Tok::Nl)
            .any(|(t, _)| *t == Tok::P('{')),
        _ => true,
    }
}

/// **An orientation word standing as a name** (#616).  `ccw` is written as a call,
/// `ccw(a, b, c)`, and nothing else, as the retired `cw` was (#76): a document may define either
/// (`cw := ConjugateWheel(…)`),
/// and the word not followed by its `(` is then that name — `claim cw.body clear(1mm) ccw.body`,
/// `cw coincident hub`.  The parser's relation, its chain lookahead and the colouring ask it.
pub(super) fn call_named(toks: &[(Tok, Span)], at: usize) -> bool {
    matches!(toks.get(at), Some((Tok::Ident(w), _)) if call_word(w))
        && !matches!(toks.get(at + 1), Some((Tok::P('('), _)))
}

/// `repeat e in rack.profile`: a block runs over a chain's edges when the tokens from `at` (the
/// one after its word) are a name and `in`, which no count expression can begin with, `in` being
/// no operator.  The parser and the colouring both ask it.
pub(super) fn over_chain(toks: &[(Tok, Span)], at: usize) -> bool {
    matches!(
        (toks.get(at), toks.get(at + 1)),
        (Some((Tok::Ident(_), _)), Some((Tok::Ident(w), _))) if w == "in"
    ) || over_walks(toks, at)
}

/// Whether a block's header runs over several walks in step: `(ea, eb) in (…)` (#243 L8) — a
/// bracketed list of names, then `in`.
pub(super) fn over_walks(toks: &[(Tok, Span)], at: usize) -> bool {
    if !matches!(toks.get(at), Some((Tok::P('('), _))) {
        return false;
    }
    let mut i = at + 1;
    loop {
        if !matches!(toks.get(i), Some((Tok::Ident(_), _))) {
            return false;
        }
        match toks.get(i + 1) {
            Some((Tok::P(','), _)) => i += 2,
            Some((Tok::P(')'), _)) => break,
            _ => return false,
        }
    }
    matches!(toks.get(i + 2), Some((Tok::Ident(w), _)) if w == "in")
}

/// Whether the operator registry admits this joint word — not `ccw` or `cw`, which are calls and
/// never stand between operands, so `hub coincident cw.rim.center` reads a name after the joint
/// (#616).
pub(super) fn joint_word(w: &str) -> bool {
    is_operator(w) && !call_word(w)
}

/// **A relation word standing as a name at a line's end** (#904, finding 21).  A line ending in a
/// joint word continues its chain onto the next (§6.6) — but a document may name an element with
/// the word (`level := point`), and that name, bare and last on its line after another joint's
/// word, is the joint's right operand: `std.origin distance(>= 0mm, along: u) level` relates the
/// origin to the point `level` and ends there, where it once read `level` as a second word and took
/// the next line's first name as its operand.  The parser's joint and the colouring both ask it.
pub(super) fn named_at_line_end(toks: &[(Tok, Span)], i: usize, words: &Words) -> bool {
    let Some((Tok::Ident(w), _)) = toks.get(i) else { return false };
    let at = |k: usize| toks.get(k).map(|(t, _)| t);
    let follows_word = i > 0 && match at(i - 1) {
        Some(Tok::P(')')) => true,
        Some(Tok::Ident(v)) => words.joins(v) || words.precedes(v),
        _ => false,
    };
    words.joins(w)
        && matches!(at(i + 1), Some(Tok::Nl | Tok::P('}')) | None)
        && follows_word
        && (0..toks.len()).any(|k| {
            matches!(&toks[k].0, Tok::Ident(n) if n == w)
                && at(k + 1) == Some(&Tok::Define)
                && (k == 0 || matches!(at(k - 1), Some(Tok::Nl | Tok::P('{') | Tok::P('}')))
                    || matches!(at(k - 1), Some(Tok::Ident(m)) if MODIFIERS.contains(&m.as_str())))
        })
}

/// The words that shape a statement without naming anything — a modifier the parser eats where it
/// stands.  `as` binds a name after it, which is why `highlight` treats that one specially.
pub(super) const MODIFIERS: [&str; 10] = [
    "over", "as", "at", "hint", "class", "from", "in", "construction", "param", "of",
];

/// The modifiers a statement may open with and still be at its start — the word after them is
/// the one that says what the statement is.
pub(super) const QUALIFIERS: [&str; 1] = ["construction"];

/// Whether `w` opens a statement as a modifier does, one retired among them: what it stood before
/// is read as it was meant, and the word alone is said.
pub(super) fn qualifies(w: &str) -> bool {
    QUALIFIERS.contains(&w) || w == "private"
}

/// What the modifier retired in [0.417] (#2015) is told, wherever it stands.
pub(crate) const PRIVATE: &str = "`private` is retired (#2015): nothing a component makes is a name \
    outside it but what it says it gives.  Take the word out; a name to be read from outside \
    goes in `gives (…)` after the component's formals";

/// What the modifier retired in [0.354] (#76) is told, wherever it stands before a declaration.
pub(crate) const CENTERLINE: &str = "`centerline` is retired (#76): an axis or a centre path is \
    supporting geometry, `construction ax := …`, and how it is drawn is its drawing's to say, \
    `style m.ax { dash: 12 3 2 3 }` in the `.svd`";

/// The words that may follow a declaration's own, so `class a b` knows where its list ends.
/// A chain's joints are here too: `arc a(center: c) class construction tangent …` is one link.
const TRAILERS: [&str; 7] = ["knots", "weights", "hint", "class", "close", "in", "of"];

/// Resolve `equal` by operand kinds: line lengths or circle/arc radii.
pub fn equal_kind(left: EntKind, right: EntKind) -> Option<CKind> {
    match (left, right) {
        (EntKind::Line, EntKind::Line) => Some(CKind::EqualLength),
        (EntKind::Circle | EntKind::Arc, EntKind::Circle | EntKind::Arc) => {
            Some(CKind::EqualRadius)
        }
        _ => None,
    }
}

/// Whether a word may stand *before* its one operand — `horizontal`, `vertical`, `radius`,
/// `length` (spec §9.1), and `fix`, which holds what it stands before (`a := fix((0, 0)) point`,
/// [0.238]).  Derived from the operator table by asking it, so a word given a
/// prefix reading later joins the grammar with nothing here to edit; a retired prefix spelling
/// (`distance` on a line) is still read, to be refused with the word it became.
pub(super) fn prefix_word(w: &str) -> bool {
    use crate::constraints::{prefix_op, retired_prefix, step_word};
    step_word(w)
        || w == "fix"
        || [EntKind::Line, EntKind::Circle, EntKind::Arc]
            .iter()
            .any(|&k| prefix_op(w, k).is_some() || retired_prefix(w, k).is_some())
}

/// Past the signs a reference beginning at `j` may be written with (`-std.x`, `-(-std.x)`,
/// #1897), and how many brackets they opened: what `P::refr` reads before its name.
pub(super) fn past_signs(toks: &[(Tok, Span)], mut j: usize) -> (usize, usize) {
    let at = |j: usize| toks.get(j).map(|(t, _)| t);
    let mut open = 0;
    while at(j) == Some(&Tok::P('-')) {
        j += 1;
        if at(j) == Some(&Tok::P('(')) {
            (j, open) = (j + 1, open + 1);
        }
    }
    (j, open)
}

/// The token index just past a reference beginning at `j` — a name, then any run of `.field` and
/// `[index]`, after any sign it is turned round by — or `None` where no reference begins there.
/// The parser's lookaheads ask it, and
/// the notation's (`joined_at`).
pub(super) fn past_ref(toks: &[(Tok, Span)], j: usize) -> Option<usize> {
    let (mut j, open) = past_signs(toks, j);
    word_at(toks, j)?;
    j += 1;
    loop {
        match toks.get(j).map(|(t, _)| t) {
            Some(Tok::P('.')) => j += 2,
            // an index unclosed on its line ends the reference there
            Some(Tok::P('[')) => j = past_bracket(toks, j, Brackets::Square),
            _ => break,
        }
    }
    let closed = (j..j + open).all(|k| toks.get(k).map(|(t, _)| t) == Some(&Tok::P(')')));
    closed.then_some(j + open)
}

/// **More of a body's set said at `i`** (#783 P3): `B and { p | … }`, `B or { p | … }` — a
/// reference, the word, and a set written in place.  The parser reads the statement so and the
/// notation leaves it to the parser, both by asking this.
pub(super) fn joined_at(toks: &[(Tok, Span)], i: usize) -> bool {
    past_ref(toks, i).is_some_and(|j| {
        matches!(word_at(toks, j), Some("and" | "or")) && set_at(toks, j + 1).is_some()
    })
}

/// The identifier at a token position, shared by parsing and highlighting.
pub(super) fn word_at(toks: &[(Tok, Span)], i: usize) -> Option<&str> {
    match toks.get(i).map(|(t, _)| t) {
        Some(Tok::Ident(n)) => Some(n.as_str()),
        _ => None,
    }
}

/// **What holds as something runs, its `every` at `i`** (#1924): past the `:` of `every t:` or
/// `every t in (a, b):`, `t` a reference — where `every q in path:` names a new point of a set.
/// The notation, the parser, the colouring and the signs all ask it.
pub(super) fn runs_at(toks: &[(Tok, Span)], i: usize) -> Option<usize> {
    let p = |k: usize, c: char| toks.get(k).map(|(t, _)| t) == Some(&Tok::P(c));
    let past = (word_at(toks, i)? == "every").then(|| past_ref(toks, i + 1))??;
    if p(past, ':') {
        return Some(past + 1);
    }
    let interval = word_at(toks, past) == Some("in") && p(past + 1, '(');
    let k = interval.then(|| matching(toks, past + 1))?? + 1;
    p(k, ':').then_some(k + 1)
}

/// **A set literal opening at `i`** (§6.21): `{`, one name, `|`, line breaks between them read
/// past as the lexer reads past them — the token index of the name it binds, or `None`.  The
/// parser and the colouring both ask it.
pub(super) fn set_at(toks: &[(Tok, Span)], i: usize) -> Option<usize> {
    if toks.get(i).map(|(t, _)| t) != Some(&Tok::P('{')) {
        return None;
    }
    let mut rest = toks.iter().enumerate().skip(i + 1).filter(|(_, (t, _))| *t != Tok::Nl);
    let (name, _) = rest.next().filter(|(_, (t, _))| matches!(t, Tok::Ident(_)))?;
    rest.next().is_some_and(|(_, (t, _))| *t == Tok::P('|')).then_some(name)
}

/// **A set of faces opening at `i`** (§6.21, #993): a set literal whose first statement puts its
/// bound name in `X.faces`, `X` a reference — `{ a | a in part.faces; … }` — and nothing more: the
/// token of that name there, and the one past `X`.  What its body holds are conditions, which the
/// expression reader reads, so the notation, the parser and the colouring all ask this first.
pub(super) fn faces_at(toks: &[(Tok, Span)], i: usize) -> Option<(usize, usize)> {
    let bound = set_at(toks, i)?;
    let bar = (bound..toks.len()).find(|&k| toks[k].0 == Tok::P('|'))?;
    let first = (bar + 1..toks.len()).find(|&k| toks[k].0 != Tok::Nl)?;
    if word_at(toks, first) != word_at(toks, bound) || word_at(toks, first + 1) != Some("in") {
        return None;
    }
    let end = past_ref(toks, first + 2)?;
    let member = end >= first + 5 && word_at(toks, end - 1) == Some("faces")
        && toks[end - 2].0 == Tok::P('.');
    let ends = matches!(toks.get(end).map(|(t, _)| t), Some(Tok::Nl | Tok::P('}')) | None);
    (member && ends).then_some((first, end - 2))
}

/// Which brackets a scan (`level_end`) steps over.
#[derive(Clone, Copy)]
pub(super) enum Brackets {
    /// `(` and `[`: an expression's.
    Expr,
    /// `(` alone: a word's parentheses.
    Round,
    /// `[` alone: an index.
    Square,
    /// `(`, `[` and `{`: whatever a statement's text holds.
    All,
}

impl Brackets {
    fn opens(self, c: char) -> bool {
        match self {
            Brackets::Expr => matches!(c, '(' | '['),
            Brackets::Round => c == '(',
            Brackets::Square => c == '[',
            Brackets::All => matches!(c, '(' | '[' | '{'),
        }
    }

    fn closes(self, c: char) -> bool {
        match self {
            Brackets::Expr => matches!(c, ')' | ']'),
            Brackets::Round => c == ')',
            Brackets::Square => c == ']',
            Brackets::All => matches!(c, ')' | ']' | '}'),
        }
    }
}

/// **The one bracket scanner**, for the parser's raw texts and every lookahead: from token
/// `from`, stepping over what `brackets` opens, the index of the first token that closes the level
/// the scan began on, that `stop` takes at that level, or that ends the line — else `end` (no
/// further than the tokens go).  Any closing bracket closes the level: an unbalanced text is the
/// parser's to report, and the scan only has to stop.
pub(super) fn level_end(
    toks: &[(Tok, Span)],
    from: usize,
    end: usize,
    brackets: Brackets,
    stop: impl Fn(&Tok) -> bool,
) -> usize {
    let end = end.min(toks.len());
    let mut depth = 0i32;
    for (j, (t, _)) in toks.iter().enumerate().take(end).skip(from) {
        match t {
            Tok::P(c) if brackets.opens(*c) => depth += 1,
            Tok::P(c) if brackets.closes(*c) => {
                if depth == 0 {
                    return j;
                }
                depth -= 1;
            }
            Tok::Nl => return j,
            _ if depth == 0 && stop(t) => return j,
            _ => {}
        }
    }
    end
}

/// The token index just past the bracket closing the one open at `open`, or where the line ends
/// first (an unclosed list is a syntax error the parser proper reports; a lookahead only has to
/// stop rather than run off the end).
pub(super) fn past_bracket(toks: &[(Tok, Span)], open: usize, brackets: Brackets) -> usize {
    let j = level_end(toks, open + 1, toks.len(), brackets, |_| false);
    match toks.get(j) {
        Some((Tok::P(c), _)) if brackets.closes(*c) => j + 1,
        _ => j,
    }
}

/// **`part Name(…) {` at `i`**: the definition `part` once declared (#461), retired now that
/// every braced definition is held to what it promised (#562) — read only so the parser can say
/// what to write instead.  `part` is a name a document may give (`part := solid(…)`,
/// `part above(7) q`), a set of faces in place after its word too (`part round(r: 1mm) { a | … }`).
pub(super) fn part_at(toks: &[(Tok, Span)], i: usize) -> bool {
    let at = |k: usize| toks.get(k).map(|(t, _)| t);
    matches!(at(i), Some(Tok::Ident(w)) if w == "part")
        && matches!(at(i + 1), Some(Tok::Ident(_)))
        && at(i + 2) == Some(&Tok::P('('))
        && Some(past_bracket(toks, i + 2, Brackets::Round))
            .is_some_and(|k| at(k) == Some(&Tok::P('{')) && faces_at(toks, k).is_none())
}

/// **`gives (…)` at `i`, after a component's formals** (#2015), on their line or the next: where
/// its list ends.  `gives` is a name a document may give anywhere else.
pub(super) fn gives_at(toks: &[(Tok, Span)], i: usize) -> Option<usize> {
    let at = |k: usize| toks.get(k).map(|(t, _)| t);
    if word_at(toks, i) != Some("gives") || at(i + 1) != Some(&Tok::P('(')) {
        return None;
    }
    let mut k = toks[..i].iter().rposition(|(t, _)| *t != Tok::Nl)?;
    if at(k) == Some(&Tok::P(')')) {
        // (a formal's default may hold parentheses of its own)
        let mut open = 0;
        k = toks[..=k].iter().rposition(|(t, _)| {
            open += matches!(t, Tok::P(')')) as i32 - matches!(t, Tok::P('(')) as i32;
            open == 0 || *t == Tok::Nl
        })?.checked_sub(1)?;
    }
    let named = matches!(at(k), Some(Tok::Ident(_)))
        && k.checked_sub(1).is_some_and(|c| word_at(toks, c) == Some("component"));
    named.then(|| past_bracket(toks, i + 1, Brackets::Round))
}

/// The component's `gives` that stands past the line break at `i`, the first of however many, which
/// so ends nothing: its place.
pub(super) fn gives_after(toks: &[(Tok, Span)], i: usize) -> Option<usize> {
    if i.checked_sub(1).is_none_or(|k| toks[k].0 == Tok::Nl) {
        return None;
    }
    let to = i + toks[i..].iter().position(|(t, _)| *t != Tok::Nl)?;
    gives_at(toks, to).map(|_| to)
}

/// Skip an operator and its optional parentheses for parser and highlighter lookahead.
/// Stop at a statement boundary if the list is unclosed; parsing reports the error.
pub(super) fn past_args(toks: &[(Tok, Span)], i: usize) -> usize {
    let j = i + 1;
    // `horizontal (l := line)` — the parentheses are the named link the word stands before,
    // not the word's own arguments
    if toks.get(j).map(|(t, _)| t) != Some(&Tok::P('(')) || paren_link_at(toks, j) {
        return j;
    }
    past_bracket(toks, j, Brackets::Round)
}

/// **`a word(params) b :=` or `word(params) l :=` at `i`** — a relation word being defined
/// (§9.9): its fixity, or `None`.  Names and a word, with at most one parenthesised list after
/// the word, then `:=`; a modifier in front (`param w := …`, `construction c := …`) is a
/// definition of another kind.  The parser and the colouring both ask it.
pub(super) fn word_definition_at(toks: &[(Tok, Span)], i: usize) -> Option<Fixity> {
    let first = word_at(toks, i)?;
    if MODIFIERS.contains(&first) || qualifies(first) {
        return None;
    }
    // past an operand's interface, where one is written: `: Journal`, `: std.ports.Bore`
    // ([0.217]) — the index after the operand's name and its type
    let typed = |j: usize| -> usize {
        match toks.get(j).map(|(t, _)| t) {
            Some(Tok::P(':')) => past_ref(toks, j + 1).unwrap_or(j),
            _ => j,
        }
    };
    // the word at `w`: its parameters, if any, then the last operand, its type and `:=`
    let tail = |w: usize| {
        let j = past_args(toks, w);
        word_at(toks, j).is_some() && toks.get(typed(j + 1)).map(|(t, _)| t) == Some(&Tok::Define)
    };
    let after_first = typed(i + 1);
    if word_at(toks, after_first).is_some() && tail(after_first) {
        return Some(Fixity::Infix);
    }
    tail(i).then_some(Fixity::Prefix)
}

/// The word being defined where a definition's head stands at `i`, and which way it stands: past
/// the left operand and its interface for a word between two.
pub(super) fn defined_word_at(toks: &[(Tok, Span)], i: usize) -> Option<(Fixity, usize)> {
    let fixity = word_definition_at(toks, i)?;
    let word = match (fixity, toks.get(i + 1).map(|(t, _)| t)) {
        (Fixity::Infix, Some(Tok::P(':'))) => past_ref(toks, i + 2)?,
        (Fixity::Infix, _) => i + 1,
        _ => i,
    };
    Some((fixity, word))
}

/// Whether the keyword `w` may open a chain's link in parentheses: an element's, and not `face` or
/// `solid`, which are evaluated and no chain threads.  `Through(face(bore)) cut plate` is a set's
/// call over a face (#1923), not the word `Through` before a link (#1926).
fn links(w: &str) -> bool {
    EntKind::parse(w).is_some_and(|k| !matches!(k, EntKind::Face | EntKind::Solid))
}

/// `(name := line …)` — a chain link named where it stands.  The kind keyword after `:=` is what
/// tells one from an operator's own parentheses holding a named dimension, `distance(w := 60)`.
pub(super) fn named_link_at(toks: &[(Tok, Span)], j: usize) -> bool {
    matches!(
        (toks.get(j), toks.get(j + 1), toks.get(j + 2), word_at(toks, j + 3)),
        (Some((Tok::P('('), _)), Some((Tok::Ident(_), _)), Some((Tok::Define, _)), Some(w))
            if links(w)
    )
}

/// `(line(a, b))` — a chain link in parentheses that names nothing (#952): the parentheses a
/// named link stands in, around the bare link's own text.  An element keyword then its own `(`
/// is what tells it from an operator's parentheses, which open on a name or a number.
pub(super) fn anonymous_link_at(toks: &[(Tok, Span)], j: usize) -> bool {
    matches!(
        (toks.get(j), word_at(toks, j + 1), toks.get(j + 2)),
        (Some((Tok::P('('), _)), Some(w), Some((Tok::P('('), _))) if links(w)
    )
}

/// A chain link standing in parentheses at `j`, named or not (`named_link_at`,
/// `anonymous_link_at`).
pub(super) fn paren_link_at(toks: &[(Tok, Span)], j: usize) -> bool {
    named_link_at(toks, j) || anonymous_link_at(toks, j)
}

/// `frame` at `j` as a whole value (#383): the last word of its statement, or before its class
/// or the bracket that refuses it.  Read so only there, so `frame` stays a name a document may
/// give anything else.
pub(super) fn bare_frame_at(toks: &[(Tok, Span)], j: usize) -> bool {
    word_at(toks, j) == Some("frame")
        && match toks.get(j + 1).map(|(t, _)| t) {
            None | Some(Tok::Nl) | Some(Tok::P('}')) => true,
            // its trailers, which it refuses but `class`, said where they are
            Some(Tok::Ident(w)) => ["class", "hint", "in"].contains(&w.as_str()),
            _ => false,
        }
}

/// `(name := frame)` at `j`: an `in` block's header declaring the frame it draws in (#383).
pub(super) fn named_frame_at(toks: &[(Tok, Span)], j: usize) -> bool {
    matches!(
        (toks.get(j), toks.get(j + 1), toks.get(j + 2), word_at(toks, j + 3), toks.get(j + 4)),
        (Some((Tok::P('('), _)), Some((Tok::Ident(_), _)), Some((Tok::Define, _)), Some("frame"),
         Some((Tok::P(')'), _)))
    )
}

/// The word a link opens with at `j`: the element keyword inside a named link, or the word there.
pub(super) fn link_word(toks: &[(Tok, Span)], j: usize) -> Option<&str> {
    if named_link_at(toks, j) {
        word_at(toks, j + 3)
    } else if anonymous_link_at(toks, j) {
        word_at(toks, j + 1)
    } else {
        word_at(toks, j)
    }
}

/// Shared chain lookahead: a declaration, or a prefix before an element or another
/// prefix. A standalone call such as `horizontal(bottom)` remains a relation.
pub(super) fn opens_link(w: &str, next: Option<&str>) -> bool {
    if EntKind::parse(w).is_some() {
        return true; // a declaration names itself — or nothing at all, the name being optional
    }
    // the lookahead: it is a pointer test, where `prefix_word` scans the operator table
    let Some(n) = next else { return false };
    (EntKind::parse(n).is_some() || prefix_word(n)) && prefix_word(w)
}

/// Where a relation word a file reads bare stands, as far as the file's own text says (`Words`).
#[derive(Clone, Copy, Debug, Default)]
struct Stands {
    prefix: bool,
    infix: bool,
    /// Imported: which of the two is its module's to say, and it may be no word at all.
    imported: bool,
}

/// **The relation words a file may write bare** (§9.9): those it defines (`b right_of(d) a := …`),
/// each with where it stands, and the names its `use` lines read bare (`use std.place
/// (right_of)`), which may stand either way until the module is linked (`Program::settle_words`).
/// A question of the text alone, asked once a file: the parser's lookaheads and the colouring
/// read a chain by the one answer.
#[derive(Clone, Debug, Default)]
pub(super) struct Words(BTreeMap<String, Stands>);

impl Words {
    pub(super) fn of(toks: &[(Tok, Span)]) -> Words {
        let mut out: BTreeMap<String, Stands> = BTreeMap::new();
        let mut start = true;
        for i in 0..toks.len() {
            let here = start;
            start = matches!(toks[i].0, Tok::Nl | Tok::P('{') | Tok::P('}'));
            if !here {
                continue;
            }
            if let Some((fixity, w)) = defined_word_at(toks, i) {
                let s = out.entry(word_at(toks, w).unwrap_or_default().to_string()).or_default();
                s.prefix |= fixity == Fixity::Prefix;
                s.infix |= fixity == Fixity::Infix;
            } else if word_at(toks, i) == Some("use") {
                let open = past_ref(toks, i + 1).unwrap_or(i + 1);
                if toks.get(open).map(|(t, _)| t) != Some(&Tok::P('(')) {
                    continue;
                }
                let names = toks[open + 1..].iter().map_while(|(t, _)| match t {
                    Tok::P(')') | Tok::Nl => None,
                    t => Some(t),
                });
                for t in names {
                    if let Tok::Ident(w) = t {
                        out.entry(w.clone()).or_default().imported = true;
                    }
                }
            }
        }
        Words(out)
    }

    /// Whether the file defines or imports `w`.
    pub(super) fn has(&self, w: &str) -> bool {
        self.0.contains_key(w)
    }

    /// Whether the file itself defines `w`, so its text says where it stands.
    fn own(&self, w: &str) -> Option<Stands> {
        self.0.get(w).copied().filter(|s| s.prefix || s.infix)
    }

    /// Whether `w` may stand between two operands, the language's word or the file's.
    pub(super) fn joins(&self, w: &str) -> bool {
        joint_word(w) || self.0.get(w).is_some_and(|s| s.infix || s.imported)
    }

    /// Whether `w` may stand before its one operand, the language's word or the file's.
    pub(super) fn precedes(&self, w: &str) -> bool {
        prefix_word(w) || self.0.get(w).is_some_and(|s| match self.own(w) {
            Some(own) => own.prefix,
            None => s.imported,
        })
    }

    /// Whether only the module `w` comes from says that it stands before an operand and not
    /// between two: after a joint's `->` the text reads the same.
    pub(super) fn unsettled(&self, w: &str) -> bool {
        !prefix_word(w) && self.0.contains_key(w) && self.own(w).is_none()
    }
}

/// Whether `w` may be a relation word a file defines: a word neither the language's constraints
/// nor its grammar have, `face` and `solid` among them, `to` the retired corner's.
fn definable(w: &str) -> bool {
    !is_operator(w) && !reserved_word(w) && EntKind::parse(w).is_none() && w != "to"
}

/// Whether an element is declared at `j`, in parentheses or bare — a keyword standing as a name
/// (`keyword_names`) declares none.
fn declared_at(toks: &[(Tok, Span)], j: usize, words: &Words) -> bool {
    paren_link_at(toks, j)
        || word_at(toks, j).is_some_and(|w| EntKind::parse(w).is_some())
            && !keyword_names(toks, j, words)
}

/// **A word standing before the link it states something of**, at `i`: the language's
/// (`opens_link`) or a file's (§9.9), before an element declared there or another such word.  A
/// word the file neither defines nor imports is read so by its place alone, before an element, so
/// it is said to be no relation word rather than left as text the statement did not want.
pub(super) fn leads(toks: &[(Tok, Span)], i: usize, words: &Words) -> bool {
    let Some(w) = word_at(toks, i) else { return false };
    let j = past_args(toks, i);
    if opens_link(w, link_word(toks, j)) {
        return true;
    }
    let unknown = definable(w) && !words.has(w);
    (words.precedes(w) || unknown) && !call_word(w) && declared_at(toks, j, words)
        || words.precedes(w) && leads(toks, j, words)
}

/// A word the file defines between two operands alone, at `i` before an element with no operand
/// before it: read as standing before the link, so its use is refused in the word's own terms
/// (`flatten::words::no_word`).
pub(super) fn wants_left(toks: &[(Tok, Span)], i: usize, words: &Words) -> bool {
    word_at(toks, i).is_some_and(|w| words.own(w).is_some_and(|s| !s.prefix))
        && declared_at(toks, past_args(toks, i), words)
}

/// **A defined word standing at a joint**, at `i` (§9.9).  Beside a link with nothing between
/// them (`!after`), whatever stands before an operand is the word relating the two.  After a
/// joint's `->` or another of its words a name may be the next link instead, so a word there has
/// its parentheses, or an element after it, or is one the file defines or imports and names no
/// element with.
pub(super) fn defined_joint(toks: &[(Tok, Span)], i: usize, after: bool, words: &Words) -> bool {
    let Some(w) = word_at(toks, i).filter(|w| definable(w)) else { return false };
    let j = past_args(toks, i);
    if j > i + 1 || declared_at(toks, j, words) || leads(toks, j, words) {
        return true;
    }
    let next = toks.get(j).map(|(t, _)| t);
    if !after {
        return words.joins(w) || matches!(next, Some(Tok::Ident(n)) if !reserved_word(n));
    }
    let named = || toks.windows(2).any(|p| {
        matches!(&p[0].0, Tok::Ident(n) if n == w) && p[1].0 == Tok::Define
    });
    words.has(w) && next != Some(&Tok::Arrow) && !named()
}

/// **An element keyword standing as a name** at `i` ([0.239], #107).  A keyword declares where it
/// says what it makes — `line(a, b)`, `line hint(…)`, a definition's value, a statement or a
/// prefix's whole operand (`horizontal line`) — and where a chain's `->` threads it, `line -> arc`.
/// Bare anywhere a relation wants an operand it is a name, resolved or refused as any is, and
/// never an element nobody wrote: `p distance(r) axis` is about the formal `axis`.  So it is
/// before a `.` or an `[`, and after a prefix word where the definition around it has a formal so
/// called (`radius(5mm) circle`).  The parser and the colouring both ask it.
pub(super) fn keyword_names(toks: &[(Tok, Span)], i: usize, words: &Words) -> bool {
    let at = |k: usize| toks.get(k).map(|(t, _)| t);
    if word_at(toks, i).is_none_or(|w| EntKind::parse(w).is_none()) {
        return false;
    }
    match at(i + 1) {
        Some(Tok::P('.' | '[')) => return true,
        Some(Tok::P('(' | ':') | Tok::Define | Tok::Arrow) => return false,
        _ => {}
    }
    // the joint after it, its words read past to where a misplaced marker would stand (the
    // parser's refusal, `second_marker`, is then the one message): the first a joint's whatever
    // it stands before, `line distance(3mm) line`
    let mut j = i + 1;
    while word_at(toks, j).is_some_and(|w| words.joins(w)
        && (j == i + 1 || !leads(toks, j, words)))
    {
        j = past_args(toks, j);
    }
    let (after, threaded) = (j > i + 1, at(j) == Some(&Tok::Arrow));
    let (before, prefixed) = match words_before(toks, i, words) {
        Before::Declares => return false,
        Before::Joint => (true, false),
        Before::Prefix => (false, true),
        Before::Nothing => (false, false),
    };
    if threaded || !(before || after || prefixed) {
        return false;
    }
    let trailed = !after && word_at(toks, i + 1).is_some_and(|w| TRAILERS.contains(&w));
    match prefixed || trailed {
        true => is_formal(toks, i),
        false => true,
    }
}

/// What the words standing before a link state (`keyword_names`).
enum Before {
    Nothing,
    /// A prefix word: opening a statement, `horizontal line`, or past a joint's own word,
    /// `a equal horizontal line`.
    Prefix,
    /// A relation to the operand before them, with no `->` in it.
    Joint,
    /// A joint a `->` threads, or a definition's `:=`, whose value it is.
    Declares,
}

/// The run of words and their parentheses read back from the link at `i`, past the line breaks a
/// joint word may be followed by, to the operand, the marker or the statement's start before it.
fn words_before(toks: &[(Tok, Span)], i: usize, known: &Words) -> Before {
    let mut j = i;
    // the words read, and whether the nearest may be a prefix
    let (mut words, mut prefix) = (0, false);
    loop {
        // back past the breaks between a joint's word and what it is continued onto
        let mut k = j;
        while k > 0 && toks[k - 1].0 == Tok::Nl {
            k -= 1;
        }
        let broken = k < j;
        let Some(last) = k.checked_sub(1) else { break };
        let word = match toks[last].0 {
            Tok::Arrow | Tok::Define => return Before::Declares,
            // a word's own parentheses, back to the word
            Tok::P(')') => {
                let mut depth = 0usize;
                let open = (0..=last).rev().find(|&m| {
                    match toks[m].0 {
                        Tok::P(')') => depth += 1,
                        Tok::P('(') => depth -= 1,
                        _ => {}
                    }
                    depth == 0
                });
                open.and_then(|m| m.checked_sub(1))
            }
            _ => Some(last),
        };
        match word.filter(|&m| word_at(toks, m).is_some_and(|w| known.joins(w) || known.precedes(w))
            // `level` ending a line as the operand it names, which no line continues
            && !(broken && named_at_line_end(toks, m, known)))
        {
            Some(m) => {
                j = m;
                words += 1;
                prefix |= words == 1 && word_at(toks, m).is_some_and(|w| known.precedes(w));
            }
            None if words > 1 && prefix => return Before::Prefix,
            // an operand before the words, on their own line
            None if j < i && !broken
                && matches!(toks[last].0, Tok::Ident(_) | Tok::P(')' | ']')) => return Before::Joint,
            None => break,
        }
    }
    if j < i { Before::Prefix } else { Before::Nothing }
}

/// Whether the word at `i` is the name of a formal of the definition it stands in, `NAME:` in the
/// header before the outermost brace open there.
fn is_formal(toks: &[(Tok, Span)], i: usize) -> bool {
    let (mut depth, mut header) = (0usize, 0usize);
    // where the header of the braces open here starts, and the brace
    let mut open = None;
    for (k, (t, _)) in toks[..i].iter().enumerate() {
        match t {
            Tok::P('(' | '[') => depth += 1,
            Tok::P('{') => {
                if open.is_none() && depth == 0 {
                    open = Some((k, header));
                }
                depth += 1;
            }
            Tok::P(')' | ']' | '}') => {
                depth = depth.saturating_sub(1);
                if depth == 0 && *t == Tok::P('}') {
                    (open, header) = (None, k + 1);
                }
            }
            Tok::Nl if depth == 0 => header = k + 1,
            _ => {}
        }
    }
    open.is_some_and(|(brace, from)| (from..brace).any(|k| {
        word_at(toks, k) == word_at(toks, i) && toks[k + 1].0 == Tok::P(':')
    }))
}

/// A word: a letter or `_`, then letters, digits and `_`, whatever the grammar keeps it for.
pub fn is_word(s: &str) -> bool {
    let mut cs = s.chars();
    matches!(cs.next(), Some(c) if ident_start(c)) && cs.all(ident_char)
}

/// A valid identifier that is not reserved by the grammar — no element keyword, trailing clause
/// or joint, and none of the words a statement is shaped by.  Used by source edits that
/// introduce names.
pub fn is_name(s: &str) -> bool {
    is_word(s)
        && EntKind::parse(s).is_none()
        && !trails_decl(s)
        && !ENERGY_WORDS.contains(&s)
        && !JOINERS.contains(&s)
        && !MODIFIERS.contains(&s)
        && !OPENERS.contains(&s)
}

/// The words that join conditions (#952), `when a > 0mm and b > 0mm`: no name, so a line ending
/// in one, or the next opening with `and` or `or`, goes on with it (`lexer::lex`).
pub(crate) const JOINERS: [&str; 3] = ["and", "or", "not"];

/// What a curve is stationary for (#121), `rope minimizes …`; no name either.
pub(super) const ENERGY_WORDS: [&str; 2] = ["minimizes", "maximizes"];

/// **A word the grammar keeps for itself** (§9.9): an element keyword, a trailing clause, a body
/// word, a modifier or a word opening a statement — what no relation word may be defined as,
/// whatever its fixity.  The constraint words are not here: which of them a definition collides
/// with depends on the fixity (`constraints::builtin_word`).
pub fn reserved_word(s: &str) -> bool {
    EntKind::parse(s).is_some()
        || TRAILERS.contains(&s)
        || ENERGY_WORDS.contains(&s)
        || JOINERS.contains(&s)
        || ["through", "bound", "next", "prev"].contains(&s)
        || MODIFIERS.contains(&s)
        || OPENERS.contains(&s)
}

/// A trailing clause or joint; also terminates class lists and reserves optional names.
pub(super) fn trails_decl(w: &str) -> bool {
    TRAILERS.contains(&w) || joint_word(w)
}

/// The index of the bracket closing the one opening at `i`, any of `(`, `[`, `{`.
pub(crate) fn matching(t: &[(super::lexer::Tok, super::Span)], i: usize) -> Option<usize> {
    use super::lexer::Tok;
    let mut depth = 0usize;
    for (k, (tok, _)) in t.iter().enumerate().skip(i) {
        match tok {
            Tok::P('(' | '[' | '{') => depth += 1,
            Tok::P(')' | ']' | '}') => {
                depth = depth.checked_sub(1)?;
                if depth == 0 {
                    return Some(k);
                }
            }
            _ => {}
        }
    }
    None
}
