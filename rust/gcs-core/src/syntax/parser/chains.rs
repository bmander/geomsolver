//! Chain parsing, boundary threading, and relation desugaring.

use super::P;
use crate::constraints::{is_operator, tangency_at, Fixity, Touch};
use crate::model::EntKind;
use crate::style::Classes;
use crate::syntax::lexer::Tok;
use crate::syntax::names::refs_eq;
use crate::syntax::words::{
    self, anonymous_link_at, defined_joint, joint_word, leads, named_link_at, paren_link_at,
    past_args, prefix_word, word_at, BLOCKS, OPENERS,
};
use crate::syntax::{
    build_rank, ref_text, under_root, Arg, Chained, Decl, DeclName, Fall, Kid, Name, OpArg,
    OpenJoint,
    OpenNamed, OpenSide, Ref, Relation, Seg, Span, Stmt, StmtKind, SynErr, Written,
};

/// The word a corner round is written with at a joint (#576).
const ROUND: &str = "round";

/// A declaration exposes child slots for threading; a reference leaves its declaration
/// untouched. Only `->` requests a shared boundary point.
enum LinkBody {
    /// `bottom := line(b1, b2)` — the chain declares it, so the keyword says what kind it is.
    /// Boxed because a `Decl` is many times a `Ref`, and a chain holds a `Vec` of these.
    Decl(Box<Decl>),
    /// `a_br` — the chain names one declared elsewhere.  What kind it is, only elaboration
    /// knows: a name may be declared further down the file, or come from a component.
    Ref(Ref),
}

/// A joint between two links: whether the `->` marker threads it, the words standing at it (each
/// with whatever stood in its parentheses), and where its text runs — from the marker (or the
/// first word, where there is no marker) through the last word's arguments, and through `close`
/// for the joint that seals a loop.  At least one of marker and word is present; the grammar has
/// no empty joint.
struct Joint {
    thread: bool,
    /// The relations stated at this joint — `-> equal angle(30deg)` states both at the corner
    /// just threaded.  Each word carries its own parentheses and its own span, so each desugars
    /// to a statement of its own.
    words: Vec<(String, Vec<OpArg>, Span)>,
    span: Span,
    /// The joint's own statements are skipped where its structure was refused — a threaded
    /// circle, a `close` over one link — so one mistake is one message.
    sound: bool,
    /// A corner round standing at the joint (#576), `-> round(r: R)`: the whole of what the
    /// joint states.
    round: Option<RoundWord>,
}

/// `round(r: R)` or `(k := round(r: R))` at a threaded joint (#576): the arc's name where one is
/// written, the radius as written and where, and where the word's text runs.
struct RoundWord {
    name: Option<Name>,
    radius: (String, Span),
    span: Span,
}

/// Where a round's arc meets its two lines, worked out by `P::round_corner`: the corner they
/// were written meeting at, where a side named it, and the two points the arc is tangent at —
/// the arriving line's exit and the leaving line's entry, each its own point now — and the
/// plane the arc is drawn in, its lines' where the chain declares one.
struct RoundEnds {
    corner: Option<Ref>,
    start: Ref,
    end: Ref,
    membership: crate::syntax::Membership,
}

/// The trailing clauses a chain's line carried (`P::chain_trailers`): a placement and where it
/// is written, the seeds, and a class and where it is written.
struct ChainTrailers {
    place: Option<(f64, f64)>,
    place_span: Span,
    seeds: Vec<OpArg>,
    class: Classes,
    class_span: Span,
}

/// How each worded joint of a chain splices when its statement is doomed (`Chained`): a
/// threaded one steps down to the bare corner; an unthreaded one becomes a statement break, its
/// span grown over a terminal name-link that a break would leave dangling; in a chain that
/// closes (`closed`) no break is safe — it would re-aim the `close` — so the joint is Stuck.
fn spellings(joints: &[Joint], closed: bool, links: &[Link], whole: Span) -> Vec<(Span, Fall)> {
    let n = links.len();
    joints
        .iter()
        .enumerate()
        .map(|(k, j)| {
            if j.thread {
                return (j.span, Fall::Joint);
            }
            // nor where the next link opens with a word that may yet stand between the two
            if closed || links.get(k + 1).is_some_and(|l| l.unsettled > 0) {
                return (j.span, Fall::Stuck);
            }
            let mut sp = j.span;
            if k == 0 && links[0].kind().is_none() {
                sp = Span::new(links[0].span.lo as usize, sp.hi as usize);
            }
            if k + 1 == n - 1 && links[n - 1].kind().is_none() {
                // …and through the trailing clauses: a placement or a seed after the
                // chain qualifies this line's statements, so text a break left standing
                // behind the taken name-link would dangle
                sp = Span::new(sp.lo as usize, whole.hi as usize);
            }
            (sp, Fall::Infix)
        })
        .collect()
}

/// One link of a chain while it is being read: the unary constraint words standing before it,
/// what it stands on, and where its text sits.
struct Link {
    /// The words standing before it, each with its own parentheses: `horizontal`, `radius(25)`.
    prefixes: Vec<(Name, Vec<OpArg>)>,
    /// How many of them, from the first, may stand at the joint before the link instead: imported
    /// words, which their module says the place of (`Program::unsettled`).
    unsettled: usize,
    body: LinkBody,
    /// Where the link's text runs, which is not the declaration's: it starts at the element
    /// keyword rather than at the name.
    span: Span,
}

impl Link {
    /// The entity this link is about, as a relation written over it would name it — the
    /// resolution key, since a corner welds by name and an anonymous link has nothing else.
    fn entity(&self) -> Ref {
        match &self.body {
            LinkBody::Decl(d) => {
                Ref { root: d.name.key().clone(), path: Vec::new(), span: d.name.span() }
            }
            LinkBody::Ref(r) => r.clone(),
        }
    }

    /// What kind of entity it is, where that is known *here* — a declaration says so with its
    /// keyword, and a name does not say until elaboration resolves it.
    fn kind(&self) -> Option<EntKind> {
        match &self.body {
            LinkBody::Decl(d) => Some(d.kind),
            LinkBody::Ref(_) => None,
        }
    }

    /// Where to point a complaint about this link.  An **anonymous** declaration's name span is
    /// empty — it marks where a name *would* go — and a caret with nothing under it says
    /// nothing, so the link's own text stands in: the keyword a reader can see.
    fn span_of_name(&self) -> Span {
        match &self.body {
            LinkBody::Decl(d) => d.name.shown().map(|n| n.span).unwrap_or(self.span),
            LinkBody::Ref(r) => r.span,
        }
    }
}

/// One boundary link of a body's trailing open joint, read while the chain's links are still
/// in hand — what `open_finish` turns into an `OpenSide` once desugaring has given the link's
/// declaration its statement id.
struct OpenEnd {
    kind: EntKind,
    slot: usize,
    declared: bool,
    boundary: Ref,
    entity: Ref,
}
/// What the field at a boundary slot is called, for a message about it.
fn boundary_name(k: EntKind, slot: usize) -> &'static str {
    k.end_name(slot).unwrap_or("end")
}

/// How one of a joint's words records its spelling: a word with siblings spans itself alone
/// and is a `Member` of the one written joint, and an only word carries the joint's whole
/// span and its one-word doom.  Three joints state words — mid-chain, `close` and a block
/// body's open end — and this is the one protocol they share.
fn word_spelling(n: usize, wspan: Span, of: Span, fall: Fall) -> (Span, Chained) {
    if n > 1 {
        (wspan, Chained::Member { of, fall, out_of: n as u32 })
    } else {
        (of, fall.into())
    }
}

/// The reference standing in one of a link's child slots, where the link declares one.  A link
/// that only *names* an element has no list to read, and a slot seeded with `hint(…)` names
/// nothing, so both read as unfilled — the rule `thread` and an open joint's ends ask alike,
/// stated once.
fn slot_ref(link: &Link, slot: usize) -> Option<Ref> {
    match &link.body {
        LinkBody::Decl(d) => {
            d.children.get(slot).and_then(|v| v.first()).and_then(|kid| kid.as_ref()).cloned()
        }
        LinkBody::Ref(_) => None,
    }
}

/// The slot a link is entered at and the one it is left at, as the chain walks it (`walks`): its
/// kind's entry and exit, or the other way round where it is walked back.  `None` for a kind with
/// no ends, and for a link that only names an element.
fn walked(link: &Link, back: bool) -> Option<(usize, usize)> {
    let e = link.kind()?.ends()?;
    Some(if back { (e.exit, e.entry) } else { (e.entry, e.exit) })
}

/// **Which links a chain walks from their end** (#363 S4, #528): an arc both of whose ends are
/// written is entered at its end where the link before leaves there, or left at its start where the
/// link after enters there.  Asked of the whole chain before any joint is threaded, so both of an
/// arc's joints, a corner nobody named and the words standing at each read it the one way round.
fn walks(links: &[Link], joints: &[Joint], close: Option<&Joint>) -> Vec<bool> {
    let n = links.len();
    let mut back = vec![false; n];
    let both = |i: usize| {
        let d = links[i].kind() == Some(EntKind::Arc);
        d && walked(&links[i], false).is_some_and(|(s, e)| {
            slot_ref(&links[i], s).is_some() && slot_ref(&links[i], e).is_some()
        })
    };
    let pairs: Vec<(usize, usize)> = joints
        .iter()
        .enumerate()
        .filter(|(_, j)| j.thread)
        .map(|(k, _)| (k, k + 1))
        .chain(close.map(|_| (n - 1, 0)))
        .filter(|(l, r)| l != r)
        .collect();
    // one arc's direction may say its neighbour's; each is turned once, so this ends
    loop {
        let mut turned = false;
        for &(l, r) in &pairs {
            let at = |i: usize, back: bool, exit: bool| {
                let (a, b) = walked(&links[i], back)?;
                slot_ref(&links[i], if exit { b } else { a })
            };
            let (Some(p), Some(q)) = (at(l, back[l], true), at(r, back[r], false)) else {
                continue;
            };
            if refs_eq(&p, &q) {
                continue;
            }
            // the other end of the arc after, or of the arc before, is where the two meet
            for (i, end, met) in [(r, at(r, true, false), &p), (l, at(l, true, true), &q)] {
                if !back[i] && both(i) && end.is_some_and(|e| refs_eq(&e, met)) {
                    back[i] = true;
                    turned = true;
                    break;
                }
            }
        }
        if !turned {
            return back;
        }
    }
}

/// The links joint `k` of a chain threads, and then every link of the run it stands in, first to
/// last: which way an arc is walked is the whole run's to say (`walks`).  `joined` says which
/// joints thread, the last of them the one from the last link back to the first; a run that
/// comes round names its first link again at its end.
fn welded(joined: &[bool], k: usize) -> impl Iterator<Item = usize> {
    let n = joined.len();
    let (mut lo, mut hi) = (k, k);
    while (lo + n - 1) % n != k && joined[(lo + n - 1) % n] {
        lo = (lo + n - 1) % n;
    }
    while (hi + 1) % n != lo && joined[(hi + 1) % n] {
        hi = (hi + 1) % n;
    }
    let run = (hi + n - lo) % n + 2;
    [k, (k + 1) % n].into_iter().chain((0..run).map(move |s| (lo + s) % n))
}

/// One side of a joint, as `P::joint_relation` reads it: the link, its kind where that is known
/// here, and which of its ends stands at the joint as the chain walks it (`walks`).
#[derive(Clone, Copy)]
struct Side<'a> {
    ent: &'a Ref,
    kind: Option<EntKind>,
    end: Option<usize>,
}

/// The dotted name a mint gives a boundary child — the entity's own name and the field, since
/// the dotted path *is* the anonymous child's name (§6.2).
fn boundary_ref(root: Name, kind: EntKind, slot: usize) -> Ref {
    Ref {
        root,
        path: vec![Seg::Field(Name::new(boundary_name(kind, slot)))],
        span: Span::default(),
    }
}
/// The relation a chain states by a word over its operands, as a lone statement writing the same
/// word would: a prefix word over its link, a joint's word between two, a round's rows.
fn word_relation(
    word: Name,
    fixity: Fixity,
    ops: Vec<Ref>,
    args: Vec<OpArg>,
    span: Span,
    lowered: crate::syntax::Lowered,
) -> Relation {
    Relation {
        place: None,
        place_span: Span::default(),
        form: crate::syntax::RelationForm::Written(Written {
            word,
            fixity,
            ops,
            args,
            span,
            rates: Vec::new(),
            lowered,
        }),
        claim: false,
        witness: None,
        class: Classes::default(),
        class_span: Span::default(),
        word: None,
        along: None,
        used: None,
        space: false,
        over: None,
        initially: false,
        within: Vec::new(),
        name: None,
    }
}

/// The declaration statements of an open joint's first and last links among what the chain
/// emitted: both are declarations (`P::open_ends` said so), and links emit theirs in link order,
/// so they are the slice's first and last `Decl`.
fn boundary_decls(made: &[Stmt]) -> Option<(crate::syntax::StmtId, crate::syntax::StmtId)> {
    let mut decls = made.iter().filter(|s| matches!(s.kind, StmtKind::Decl(_)));
    let first = decls.next()?.id;
    Some((first, decls.last().map_or(first, |s| s.id)))
}

/// The links a named chain walks, in order: each link, and between two that a round joins the
/// arc it mints (#576) — the edge the walk runs along there — and after the last, the closing
/// joint's.
fn chain_links(links: &[Link], joints: &[Joint], close: Option<&Joint>) -> Vec<Ref> {
    let mut out = Vec::new();
    for (k, link) in links.iter().enumerate() {
        out.push(link.entity());
        let j = if k + 1 < links.len() { joints.get(k) } else { close };
        if let Some(rw) = j.and_then(|j| j.round.as_ref()) {
            out.push(round_ref(rw));
        }
    }
    out
}

/// What a round's arc resolves by: the name written for it, or a key minted where one would go
/// (`(k := round(…))`), as an anonymous declaration's is.
fn round_name(rw: &RoundWord) -> DeclName {
    match &rw.name {
        Some(n) => DeclName::Written(n.clone()),
        None => DeclName::Key(Name {
            text: format!("#a{}", rw.span.hi),
            span: Span::at(rw.span.lo as usize),
        }),
    }
}

/// The reference a statement names a round's arc by.
fn round_ref(rw: &RoundWord) -> Ref {
    let name = round_name(rw);
    let root = name.key().clone();
    Ref { span: root.span, root, path: Vec::new() }
}

/// Why a round does not stand beside an arc the chain walks from its end.
fn round_walks(arc: &Ref) -> String {
    format!("a round walks an arc beside it from its start, and `{}` is written to be walked from \
        its end — write its ends the other way round, with `sense: cw` where it turns clockwise",
        ref_text(arc))
}

/// The point at one end of a link, as a relation names it: its own field (`side.p2`,
/// `window.end`), past the link's name however dotted — a line's where the link names an element
/// declared elsewhere, whose kind only elaboration knows (and refuses there where it is a curve,
/// `program::names`).
fn end_ref(link: &Link, slot: usize) -> Ref {
    let mut r = link.entity();
    let kind = link.kind().unwrap_or(EntKind::Line);
    r.path.push(Seg::Field(Name::new(boundary_name(kind, slot))));
    r.span = Span::default();
    r
}

impl<'a> P<'a> {
    /// Whether what stands here opens a declaration — possibly a chain of them.
    pub(super) fn chain_starts(&self) -> bool {
        // `(ab := line(a, b)) -> …` — a link named where it stands, or one in parentheses
        // naming nothing, `(line(a, b)) -> …` (#952)
        if paren_link_at(&self.t, self.i) {
            return true;
        }
        // `-std.x parallel l`: an operand turned round (#1897) opens no other statement
        if self.peek() == Some(&Tok::P('-')) {
            return self.past_ref(self.i).is_some_and(|j| {
                self.word_at(j).is_some_and(joint_word)
            });
        }
        let Some(Tok::Ident(w)) = self.peek() else { return false };
        // `a_br equal a_tr` — a name, then a word that relates it to another.  Nothing else in
        // the language has that shape: a statement opening with a bare name is an instance, and
        // that is a call.  `claim parallel(…)` has the shape too — a binary relation's name
        // doubles as an infix joint word — but `claim` qualifies a statement, it never names an
        // element: a word that *opens* a statement is not an operand, however the next word reads
        // — save a block's word a document has defined, standing as that name (#598), and an
        // orientation word with no `(` after it (#616)
        if (!OPENERS.contains(&w.as_str())
            || BLOCKS.contains(&w.as_str()) && !words::opens_block(&self.t, self.i))
            && EntKind::parse(w).is_none()
            && !prefix_word(w)
            && (!is_operator(w) || words::call_named(&self.t, self.i))
        {
            // the operand may be a dotted name — `l.p1 distance(6) l.p2` — so the word that
            // relates it is looked for past the whole reference, not at the next token.  The
            // retired `to` is still recognised here, so `a to k` reaches the chain loop and its
            // migration message rather than a generic refusal.
            if let Some(j) = self.past_ref(self.i) {
                // `nl perpendicular rate(p over u)`: a rate on the right is read by a relation,
                // never a link (#339 D2)
                let k = past_args(&self.t, j);
                if self.word_at(k) == Some("rate")
                    && matches!(self.t.get(k + 1).map(|(t, _)| t), Some(Tok::P('(')))
                {
                    return false;
                }
                // `flat level`, `level` a name the file declares: a word of the file's before its
                // operand, as `horizontal level` is
                let named = self.words.precedes(w) && words::named_at_line_end(&self.t, j, &self.words);
                if matches!(self.t.get(j).map(|(t, _)| t), Some(Tok::Arrow))
                    || !named && (self.word_at(j).is_some_and(|w| joint_word(w) || w == "to")
                        || self.defined_joint_ahead(j))
                {
                    return true;
                }
            }
        }
        (leads(&self.t, self.i, &self.words) || words::wants_left(&self.t, self.i, &self.words))
            && !self.call_of_a_link()
    }

    /// Whether a word a file defines (§9.9), at `j` past a statement's first operand, stands at a
    /// chain's joint: before an element, at the end of a line its operand continues, or with more
    /// of the chain past the operand it relates.  Between two names and no more it is a relation.
    fn defined_joint_ahead(&self, j: usize) -> bool {
        if !defined_joint(&self.t, j, false, &self.words) {
            return false;
        }
        let k = past_args(&self.t, j);
        // past the end of a line only for a word the file has: an unknown one ends the statement
        let goes_on = || self.word_at(j).is_some_and(|w| self.words.has(w))
            && matches!(self.t.get(k), Some((Tok::Nl, _)));
        if goes_on() || paren_link_at(&self.t, k)
            || leads(&self.t, k, &self.words) && !words::keyword_names(&self.t, k, &self.words)
        {
            return true;
        }
        self.past_ref(k).is_some_and(|m| {
            matches!(self.t.get(m), Some((Tok::Arrow, _)))
                || self.word_at(m).is_some_and(joint_word)
                || defined_joint(&self.t, m, false, &self.words)
        })
    }

    /// `Plate(face(…))` at a statement's start: a call given an element, and no word before a
    /// link in parentheses — which nothing after it joins, and which is the file's own word only
    /// where the file defines one.
    fn call_of_a_link(&self) -> bool {
        let j = self.i + 1;
        if !anonymous_link_at(&self.t, j)
            || self.word_at(self.i).is_some_and(|w| {
                prefix_word(w) || EntKind::parse(w).is_some()
                    || self.words.precedes(w) && !self.words.unsettled(w)
            })
        {
            return false;
        }
        let past = words::matching(&self.t, j).map_or(self.t.len(), |c| c + 1);
        self.t.get(past).map(|(t, _)| t) != Some(&Tok::Arrow)
            && !self.word_at(past).is_some_and(|w| self.words.joins(w))
    }

    /// The token index just past a reference beginning at `j` — a name, then any run of
    /// `.field` and `[index]` — or `None` where no reference begins there.
    pub(super) fn past_ref(&self, j: usize) -> Option<usize> {
        crate::syntax::words::past_ref(&self.t, j)
    }

    /// The identifier at a token position, where there is one — what `opens_link` reads ahead.
    pub(super) fn word_at(&self, i: usize) -> Option<&str> {
        word_at(&self.t, i)
    }

    /// `[prefix…] decl (joint [prefix…] decl)* [joint "close"]`.  A definition hands in its name:
    /// the chain's when `->` joins its links, and otherwise its one declaration's — the value of
    /// `horizontal line(a, b)` is the line, the word stated beside it.
    pub(super) fn chain(
        &mut self,
        next_id: &mut u32,
        out: &mut Vec<Stmt>,
        name: Option<Name>,
    ) -> Option<()> {
        let lo = name.as_ref().map_or(self.here().lo as usize, |n| n.span.lo as usize);
        let (name, link_name) = match name {
            Some(n) if self.statement_has(|t| *t == Tok::Arrow) => (Some(n), None),
            n => (None, n),
        };
        let named_link = link_name.is_some();
        let mut links = vec![self.link(link_name, false)?];
        let (mut joints, close, open) = self.joints(&mut links)?;
        // `X coincident x at τ` (#391 S2): the one relation's operand read at an instant
        if let [joint] = joints.as_mut_slice() {
            if let [(word, args, _)] = joint.words.as_mut_slice() {
                self.coincident_at(word, args)?;
            }
        }
        // the trailing clauses a statement may carry — a lone infix operator is a one-joint
        // chain, so it carries them here as it would anywhere else
        let tr = self.chain_trailers(!joints.is_empty())?;
        self.end_of_stmt();
        let whole = Span::new(lo, self.prev_hi());
        if named_link && (!joints.is_empty() || close.is_some() || open.is_some()) {
            let at = joints.first().or(close.as_ref()).or(open.as_ref()).map_or(whole, |j| j.span);
            self.errs.push(SynErr {
                span: at,
                message: "a definition names one declaration, or a chain that joins every pair of \
                          its links with `->`"
                    .into(),
            });
            return None;
        }
        // whether the line's end can take a trailing clause appended later: a chain ending
        // in a name (or sealed by `close`) can, one ending in a declaration cannot
        let open_end =
            close.is_some() || matches!(links.last().map(|l| &l.body), Some(LinkBody::Ref(_)));
        let back = walks(&links, &joints, close.as_ref());
        // the open joint's boundary links, read while they are in hand — desugar consumes them
        let ends = match &open {
            Some(j) => self.open_ends(j.span, &links, &back, j.round.is_some()),
            None => None,
        };
        // an open joint's round rounds the corner the next copy is entered by: its two lines'
        // slots there given up before desugaring reads them (#576)
        let open_round = match (&open, &ends) {
            (Some(j), Some(_)) if j.round.is_some() => {
                let last = links.len() - 1;
                self.round_corner(&mut links, &back, last, 0, true, j.span)
            }
            _ => None,
        };
        let first = out.len();
        let named = name.map(|name| crate::syntax::NamedChain {
            annotations: Default::default(),
            name: crate::syntax::DeclName::Written(name),
            links: chain_links(&links, &joints, close.as_ref()),
            closed: close.is_some(),
        });
        if named.is_some() {
            self.named_chain_faults(&joints, open.as_ref());
        }
        self.desugar(links, &back, joints, close, open.is_some(), whole, next_id, out);
        // `l := line(a, b)` — the statement's text starts at its name, before the keyword
        if named_link {
            let decl = out[first..].iter_mut().find(|s| matches!(s.kind, StmtKind::Decl(_)));
            if let Some(st) = decl {
                st.span.lo = lo as u32;
            }
        }
        if let (Some(j), Some((fe, le, named))) = (open, ends) {
            match (open_round, j.round.is_some()) {
                (Some(ends), _) => self.open_round(j, fe, le, ends, &out[first..], next_id),
                // a round whose corner was refused states nothing, and welds nothing either
                (None, true) => {}
                (None, false) => self.open_finish(j, fe, le, named, &out[first..], next_id),
            }
        }
        // a placement qualifies exactly one dimension (§13.1)
        self.place_on_one(&mut out[first..], &tr, open_end, whole);
        // a seed qualifies the one statement the line states, which for a lone infix operator
        // is the statement itself
        if let Some(StmtKind::Relation(r)) = out.get_mut(first).map(|s| &mut s.kind) {
            if let Some(w) = r.form.written_mut() {
                w.args.extend(tr.seeds);
            }
        }
        if let Some(chain) = named {
            // A whole named expression, including a single anonymous link, cannot be
            // deleted by taking out just its geometry and leaving `name =` behind.
            for st in &mut out[first..] {
                if matches!(st.kind, StmtKind::Decl(_)) && st.chained == Chained::No {
                    st.chained = Chained::Link;
                }
            }
            let id = self.mint_stmt(next_id, whole)?;
            out.push(Stmt { id, kind: StmtKind::Chain(chain), span: whole, chained: Chained::Link });
        }
        Some(())
    }

    /// Every joint after the first link, each with the link it leads to (pushed onto `links`):
    /// the joints between links, the `-> close` sealing a loop, and a threaded joint left open
    /// at a block body's `}`.
    #[allow(clippy::type_complexity)]
    fn joints(&mut self, links: &mut Vec<Link>) -> Option<(Vec<Joint>, Option<Joint>, Option<Joint>)> {
        let mut joints: Vec<Joint> = Vec::new();
        let mut close: Option<Joint> = None;
        let mut open: Option<Joint> = None;
        loop {
            let start = self.here().lo as usize;
            // `->` says the two links beside it share a boundary point; a word beside it says
            // what else holds at the corner just threaded.  At least one of the two makes a
            // joint, and neither alone implies the other (spec §6.6).
            let mut thread = self.peek() == Some(&Tok::Arrow);
            // where the joint's own text ends — the last marker or word taken, so a doomed
            // joint's splice does not eat a line break the words stepped over
            let mut hi = self.prev_hi();
            if thread {
                self.i += 1;
                hi = self.prev_hi();
                // a line ending in `->` continues the chain on the next, exactly as a line
                // ending in a joint word does
                self.skip_ends();
            }
            // a corner round (#576) is the whole of its joint, read only beside a marker — a bare
            // `A round(r) B` is `std.rounds`' round of the edges where two solids' faces meet
            let round = match thread {
                true => self.round_word()?,
                false => None,
            };
            if round.is_some() {
                hi = self.prev_hi();
                self.second_marker(&mut hi, "round(…)");
                self.skip_ends();
            }
            // a run of words, each stating a relation at this joint: `-> tangent equal` is a
            // corner that is tangent there, between two links also equal in length.  A word
            // that opens a link is the next link's own — `-> vertical line right(…)` is a
            // plain corner onto a levelled line, not a `vertical` joint — which is the same
            // order of questions the colouring asks (`tint_word`), so the two cannot disagree
            let words = self.joint_words(&mut thread, &mut hi)?;
            if let (Some(_), Some((w, _, at))) = (&round, words.first()) {
                self.fail_at(*at, &format!("a round is the whole of its joint: state `{w}` \
                    between the lines as a statement of its own"));
                return None;
            }
            // the retired 0.8 list, caught so a document written against it says what to write
            if (thread || !words.is_empty())
                && self.peek() == Some(&Tok::P('('))
                && !paren_link_at(&self.t, self.i)
            {
                self.fail("a joint states its relations as bare words: `-> equal angle(30deg)` (spec §6.6)");
            }
            if !thread && words.is_empty() {
                // the retired corner word, caught here so a 0.7 document says what to write
                if self.peek_word("to") {
                    self.fail("`to` is retired: a corner is written `->` (spec §6.6)");
                    self.i += 1;
                    thread = true;
                    hi = self.prev_hi();
                } else {
                    break;
                }
            }
            // a line ending in a joint continues the chain on the next — the one place a
            // statement runs past its line's end
            self.skip_ends();
            if self.eat_word("close") {
                if !thread {
                    self.fail("a loop is a thread: a chain closes with `-> close`");
                }
                close = Some(Joint {
                    thread: true,
                    words,
                    span: Span::new(start, self.prev_hi()),
                    sound: true,
                    round,
                });
                break;
            }
            // a block body may end mid-joint: the marker (with any words) standing at the
            // body's `}` threads the chain onto the next copy's first link (issue #38).  Only
            // a *threaded* joint may dangle — an unthreaded trailing word still wants its
            // right operand, and keeps its error.
            if thread && self.in_body > 0 && self.peek() == Some(&Tok::P('}')) {
                let span = Span::new(start, hi);
                open = Some(Joint { thread, words, span, sound: true, round });
                break;
            }
            joints.push(Joint { thread, words, span: Span::new(start, hi), sound: true, round });
            links.push(self.link(None, true)?);
        }
        Some((joints, close, open))
    }

    /// **A joint's `->` stands once, before its words** ([0.338], #76): one standing after them,
    /// `A equal -> B` or `A -> equal -> B`, is refused with what to write, and stepped over.
    /// Whether one stood here; `*hi` follows it.
    fn second_marker(&mut self, hi: &mut usize, said: &str) -> bool {
        let stands = self.peek() == Some(&Tok::Arrow);
        if stands {
            self.fail(&format!("a joint's `->` stands once, before its words: `-> {said}` (spec §6.6)"));
            self.i += 1;
            *hi = self.prev_hi();
        }
        stands
    }

    /// `round(r: R)` or `(k := round(r: R))` at a threaded joint (#576), where one stands —
    /// `Some(None)` where none does, and `None` where one could not be read.  Its parentheses hold
    /// its one number, the radius, labelled `r:` or not — the dimension its `radius` states.
    fn round_word(&mut self) -> Option<Option<RoundWord>> {
        let at = |j: usize| self.t.get(j).map(|(t, _)| t);
        let named = at(self.i) == Some(&Tok::P('('))
            && matches!(at(self.i + 1), Some(Tok::Ident(_)))
            && at(self.i + 2) == Some(&Tok::Define)
            && self.word_at(self.i + 3) == Some(ROUND)
            && at(self.i + 4) == Some(&Tok::P('('));
        let bare = self.word_at(self.i) == Some(ROUND) && at(self.i + 1) == Some(&Tok::P('('));
        if !named && !bare {
            return Some(None);
        }
        let lo = self.here().lo as usize;
        let name = if named {
            self.i += 1;
            let n = self.ident()?;
            self.i += 1; // `:=`
            Some(n)
        } else {
            None
        };
        self.i += 2; // `round(`
        // its one number, the radius, labelled or not — `round(r: 2mm)`, `round(2mm)`
        let colon = matches!(self.t.get(self.i + 1), Some((Tok::P(':'), _)));
        if self.word_at(self.i) == Some("r") && colon {
            self.i += 2;
        }
        if self.peek() == Some(&Tok::P(')')) {
            self.fail("a round says its radius: `-> round(r: 2mm)`");
            return None;
        }
        let radius = self.raw_number()?;
        if !self.want_p(')') || (named && !self.want_p(')')) {
            return None;
        }
        Some(Some(RoundWord { name, radius, span: Span::new(lo, self.prev_hi()) }))
    }

    /// What a named chain may not be: left open at a block's brace, or joined by anything but
    /// `->`.
    fn named_chain_faults(&mut self, joints: &[Joint], open: Option<&Joint>) {
        if let Some(j) = open {
            self.errs.push(SynErr {
                span: j.span,
                message: "a named chain must finish before the block's closing brace".into(),
            });
        }
        if let Some(j) = joints.iter().find(|j| !j.thread) {
            self.errs.push(SynErr {
                span: j.span,
                message: "a named chain joins every pair of links with `->`".into(),
            });
        }
    }

    /// The run of words at one joint, each stating a relation there, up to a word that opens
    /// the next link; `*hi` follows the last word taken.  A `->` standing after a word is refused
    /// and read as the joint's own (`*thread`), so one mistake is one message.
    fn joint_words(
        &mut self,
        thread: &mut bool,
        hi: &mut usize,
    ) -> Option<Vec<(String, Vec<OpArg>, Span)>> {
        let mut words: Vec<(String, Vec<OpArg>, Span)> = Vec::new();
        loop {
            let Some(Tok::Ident(w)) = self.peek() else { break };
            let next = past_args(&self.t, self.i);
            // `p distance(r) axis`: the word after an operand relates it to what is named (#107),
            // where before an element declared it would be that element's prefix
            let related = words.is_empty() && words::keyword_names(&self.t, next, &self.words);
            let after = *thread || !words.is_empty();
            // a word a file defines (§9.9) stands where the language's do; beside an operand, with
            // no `->`, it can only be what relates it to the next
            let stands = joint_word(w) || defined_joint(&self.t, self.i, after, &self.words);
            let opens = (joint_word(w) || after) && leads(&self.t, self.i, &self.words);
            if !stands || !related && opens {
                break;
            }
            // a word the document names an element with, ending the line after another word, is
            // that element: the joint's right operand, not a continuation onto the next line
            if !words.is_empty() && words::named_at_line_end(&self.t, self.i, &self.words) {
                break;
            }
            let w = w.clone();
            let lo = self.here().lo as usize;
            self.i += 1;
            // an infix operator carries its own parentheses: `p1 distance(80) p2` is a
            // chain of one joint, which is the unification that makes a lone statement
            // and a chain one grammar rather than two
            let args = self.op_args(&w, Fixity::Infix)?;
            self.retired_within(&w)?;
            words.push((w, args, Span::new(lo, self.prev_hi())));
            *hi = self.prev_hi();
            // read beside its word, before the line break
            let said: Vec<String> = words.iter()
                .map(|(w, a, _)| if a.is_empty() { w.clone() } else { format!("{w}(…)") })
                .collect();
            if self.second_marker(hi, &said.join(" ")) {
                *thread = true;
                break;
            }
            // a line ending in a joint word continues its chain onto the next
            self.skip_ends();
        }
        Some(words)
    }

    /// The trailing clauses a chain's line may carry — a lone infix operator is a one-joint
    /// chain, so it carries them here as it would anywhere else: seeds, and where the line
    /// states a relation (`worded`) a class and a placement.
    fn chain_trailers(&mut self, worded: bool) -> Option<ChainTrailers> {
        let mut place = None;
        let mut place_span = Span::default();
        let mut seeds: Vec<OpArg> = Vec::new();
        let mut class = Classes::default();
        let mut class_span = Span::default();
        loop {
            if self.eat_hint_clause().is_some() {
                for h in self.hint_body("t: 0.4")? {
                    seeds.push(h.into());
                }
            } else if class.is_empty() && worded && self.peek_word("class") {
                // a class qualifies the line's one relation, as a placement does
                let (c, sp) = self.class_clause(self.here().lo as usize);
                if c.is_empty() {
                    self.fail("`class` names at least one class");
                    return None;
                }
                class = c;
                class_span = sp;
            } else if place.is_none() && worded && self.peek_word("at") {
                // a placement qualifies a *dimension*, so it is read only where the line states
                // one — after a declaration, `at (…)` is not a clause the language has
                let at = self.here().lo as usize;
                self.i += 1;
                if !self.want_p('(') {
                    return None;
                }
                let t = self.number()?;
                if !self.want_p(',') {
                    return None;
                }
                let r = self.number()?;
                if !self.want_p(')') {
                    return None;
                }
                place = Some((t, r));
                place_span = Span::new(at, self.prev_hi());
            } else {
                break;
            }
        }
        Some(ChainTrailers { place, place_span, seeds, class, class_span })
    }

    /// A placement and a class qualify exactly one relation (§13.1), so they are attached to the
    /// one relation the line states (`out`), wherever that fell among the links.  A line
    /// stating several offers no way to say which — guessing the first put callouts on
    /// statements nobody measured — so both none and several are refused.  Where no
    /// placement was written and the line offers a spot (`open_end`), the spot one *would*
    /// take is recorded all the same — an empty span at the insertion point,
    /// `Decl::hint_span`'s device — so `reconcile` can write a dragged callout down without
    /// re-deriving the line.
    fn place_on_one(&mut self, out: &mut [Stmt], tr: &ChainTrailers, open_end: bool, whole: Span) {
        let mut rels =
            out.iter_mut().filter(|s| matches!(s.kind, StmtKind::Relation(_)));
        match (rels.next(), rels.next()) {
            (Some(one), None) => {
                if let StmtKind::Relation(r) = &mut one.kind {
                    r.place = tr.place;
                    r.place_span = match (tr.place, open_end) {
                        (Some(_), _) => tr.place_span,
                        (None, true) => Span::at(whole.hi as usize),
                        (None, false) => Span::default(),
                    };
                    r.class = tr.class.clone();
                    r.class_span = tr.class_span;
                }
            }
            (Some(_), Some(_)) if tr.place.is_some() => self.errs.push(SynErr {
                span: tr.place_span,
                message: "a placement qualifies one dimension, and this line states \
                          several relations (§13.1)"
                    .to_string(),
            }),
            (None, _) if tr.place.is_some() => self.errs.push(SynErr {
                span: tr.place_span,
                message: "a placement qualifies a dimension, and this line states no \
                          relation (§13.1)"
                    .to_string(),
            }),
            _ => {}
        }
    }

    /// `[prefix…] KIND(…)`, `[prefix…] (name := KIND(…))`, or a bare name — what a link may
    /// stand on.  `name` is a definition's, handed to the one declaration it names; `after`,
    /// whether a joint stands before it.
    fn link(&mut self, name: Option<Name>, after: bool) -> Option<Link> {
        let mut prefixes: Vec<(Name, Vec<OpArg>)> = Vec::new();
        let mut unsettled = 0;
        let kind = loop {
            // `(ab := line(a, b))` — the link named where it stands — or `(line(a, b))`, its
            // parentheses around a link naming nothing (#952): the bare link, `line(a, b)`
            let named = name.is_none() && named_link_at(&self.t, self.i);
            if named || anonymous_link_at(&self.t, self.i) {
                let lo = self.here().lo as usize;
                self.i += 1; // `(`
                let n = if named {
                    let n = self.ident()?;
                    self.i += 1; // `:=`
                    Some(n)
                } else {
                    name.clone()
                };
                let kind = EntKind::parse(self.word_at(self.i)?).expect("paren_link_at");
                self.i += 1;
                let decl = self.decl(kind, n)?;
                if !self.want_p(')') {
                    return None;
                }
                let body = LinkBody::Decl(Box::new(decl));
                let span = Span::new(lo, self.prev_hi());
                return Some(Link { prefixes, unsettled, body, span });
            }
            // an operand turned round (#1897), `l parallel -std.x`: a reference, and no element
            if self.peek() == Some(&Tok::P('-')) {
                break None;
            }
            let Some(Tok::Ident(w)) = self.peek().cloned() else {
                self.fail("expected an element");
                return None;
            };
            // an element keyword bare where an operand is wanted is a name ([0.239], #107)
            if words::keyword_names(&self.t, self.i, &self.words) {
                break None;
            }
            if let Some(k) = EntKind::parse(&w) {
                break Some(k);
            }
            // a name, not a keyword: the link stands on something declared elsewhere.  A prefix
            // word only reaches here when an element follows it, so this cannot swallow one.
            if !prefix_word(&w) && !leads(&self.t, self.i, &self.words)
                && !words::wants_left(&self.t, self.i, &self.words)
            {
                if prefixes.is_empty() {
                    break None;
                }
                self.fail("expected an element");
                return None;
            }
            if after && unsettled == prefixes.len() && self.words.unsettled(&w) {
                unsettled += 1;
            }
            // a prefix word carries its own parentheses like any other operator:
            // `radius(25) circle(center: c)`
            let mut word = Name { text: w, span: self.here() };
            self.i += 1;
            let args = self.op_args(&word.text, Fixity::Prefix)?;
            // Removing a unary constraint removes its argument list with its word.
            word.span.hi = self.prev_hi() as u32;
            prefixes.push((word, args));
        };
        let lo = self.here().lo as usize;
        let Some(kind) = kind else {
            if name.is_some() {
                self.fail("a definition names a declaration here: `name := line(…)`");
                return None;
            }
            let r = self.refr()?;
            return Some(Link { prefixes, unsettled, span: r.span, body: LinkBody::Ref(r) });
        };
        self.i += 1; // the kind keyword
        let decl = self.decl(kind, name)?;
        let body = LinkBody::Decl(Box::new(decl));
        Some(Link { prefixes, unsettled, body, span: Span::new(lo, self.prev_hi()) })
    }

    /// The statements a chain is sugar for, in the order their text sits: each link's prefix
    /// relations, its declaration, and between links the joint that binds them.
    #[allow(clippy::too_many_arguments)]
    fn desugar(
        &mut self,
        mut links: Vec<Link>,
        back: &[bool],
        mut joints: Vec<Joint>,
        mut close: Option<Joint>,
        open: bool,
        whole: Span,
        next_id: &mut u32,
        out: &mut Vec<Stmt>,
    ) {
        let chained = links.len() > 1 || close.is_some() || open;
        let n = links.len();
        // **A lone infix operator is a one-joint chain**, and that is a unification rather than
        // a new case — but the statement it makes occupies its whole line, so it is recorded as
        // the ordinary statement it is: a whole-line span to splice, and no chain to be part of.
        let lone = n == 2
            && joints.len() == 1
            && close.is_none()
            && !joints[0].thread
            && joints[0].words.len() == 1
            && links.iter().all(|l| l.kind().is_none());

        // **threading is stated at the joint, never inferred** (spec §6.6): `->` says the two
        // links beside it share a boundary point, and its absence says they do not — so a chain
        // may mix declarations and names freely, and each marker is judged where it stands.
        // A marker needs an end on each side it can see, which is exactly a line or an arc; a
        // side that only names an element has a kind only elaboration knows, and is trusted to
        // the point the other side names.
        self.judge_threads(&links, &mut joints, &mut close);

        // threading: at each threaded joint the shared point is named by exactly one side, by
        // both in agreement, or — between two declarations — by nobody, in which case the chain
        // mints it (`thread`).  An end no marker reaches is an implicit child like any other
        // unwritten slot (§6.2): `(l1 := line) -> (l2 := line)` is two lines and three points,
        // one shared.
        // a round's joint rounds its corner instead (#576): the two lines give it up, each
        // ending at a point of its own, the arc's
        let mut rounds: Vec<Option<RoundEnds>> = Vec::new();
        // and where neither side here says where the two meet, one of them a name, the corner is
        // the flattener's to thread, once it has their declarations (#35)
        let mut welds: Vec<bool> = Vec::new();
        // which joints thread two links as they stand, the last the one that closes the chain
        let threads = |j: &Joint| j.thread && j.sound && j.round.is_none();
        let joined: Vec<bool> = joints.iter().map(threads)
            .chain([close.as_ref().is_some_and(threads)]).collect();
        for k in 0..joints.len() {
            let mut weld = false;
            let mut ends = None;
            if joints[k].thread && joints[k].sound {
                match joints[k].round.is_some() {
                    true => {
                        ends = self.round_corner(&mut links, back, k, k + 1, false, joints[k].span);
                        joints[k].sound = ends.is_some();
                    }
                    false => weld = self.thread(&mut links, back, k, k + 1, joints[k].span),
                }
            }
            rounds.push(ends);
            welds.push(weld);
        }
        let mut sealed = None;
        let mut seal_weld = false;
        if let Some(c) = close.as_mut().filter(|c| c.sound) {
            match c.round.is_some() {
                true => {
                    sealed = self.round_corner(&mut links, back, n - 1, 0, false, c.span);
                    c.sound = sealed.is_some();
                }
                false => seal_weld = self.thread(&mut links, back, n - 1, 0, c.span),
            }
        }
        // the links are consumed below, so what a joint needs of them — the entity and its kind
        // where that is known — is taken first, and only where there are joints to need it
        type Sig = (Ref, Option<EntKind>, Option<(usize, usize)>);
        let sig: Vec<Sig> = match chained {
            true => links.iter().zip(back).map(|(l, &b)| (l.entity(), l.kind(), walked(l, b)))
                .collect(),
            false => Vec::new(),
        };
        let left = |i: usize| {
            Side { ent: &sig[i].0, kind: sig[i].1, end: sig[i].2.map(|(_, exit)| exit) }
        };
        let right = |i: usize| {
            Side { ent: &sig[i].0, kind: sig[i].1, end: sig[i].2.map(|(entry, _)| entry) }
        };
        // how each worded joint splices when its statement is doomed
        let spell = spellings(&joints, close.is_some(), &links, whole);
        for (i, link) in links.into_iter().enumerate() {
            if i > 0 && joints[i - 1].sound {
                if let (Some(rw), Some(ends)) = (joints[i - 1].round.take(), rounds[i - 1].take()) {
                    let (from, to) = (sig[i - 1].0.clone(), sig[i].0.clone());
                    out.extend(self.round_stmts(rw, &from, &to, ends, next_id));
                }
                let j = &joints[i - 1];
                if welds[i - 1] {
                    // a statement of its own where it is the whole line; in a chain, or under a
                    // word, no splice takes the corner out and leaves what stands on it
                    let alone = n == 2 && close.is_none() && j.words.is_empty()
                        && i == 1 && sig.iter().all(|(_, kind, _)| kind.is_none());
                    let (span, how) =
                        if alone { (whole, Chained::No) } else { (j.span, Chained::Stuck) };
                    let ops = welded(&joined, i - 1).map(|l| sig[l].0.clone());
                    out.extend(self.weld_stmt(ops.collect(), j.span, span, how, next_id));
                }
                for k in 0..j.words.len() {
                    let (w, args, wspan) = &j.words[k];
                    // a word with siblings spans itself alone — the blanks around it are the
                    // splice's business, so a comment or a line break between two words is
                    // never part of either — and carries the joint's one-word doom for when
                    // the whole joint falls; the joint's only word steps down to the marker
                    // or to a statement break (`spell`)
                    let (span, how) = if lone {
                        (whole, Chained::No)
                    } else {
                        let (of, fall) = spell[i - 1];
                        word_spelling(j.words.len(), *wspan, of, fall)
                    };
                    out.extend(self.joint_stmt(
                        w,
                        args,
                        *wspan,
                        span,
                        left(i - 1),
                        right(i),
                        j.thread,
                        how,
                        next_id,
                    ));
                }
            }
            let ent = link.entity();
            let before = (i > 0).then(|| &sig[i - 1].0);
            if self.prefix_stmts(&link, &ent, before, next_id, out).is_none() {
                return;
            }
            // a link that only *names* an element declares nothing, so it emits no statement of
            // its own — the whole of what it contributes is being one end of its joints
            let LinkBody::Decl(decl) = link.body else { continue };
            let mut decl = *decl;
            // where a minted name goes: before a lone declaration's whole statement, prefix
            // words and all (`l := horizontal line(a, b)`), and round a link's declaration in
            // a chain (`horizontal (l := line(a, b)) -> …`), since `:=` binds looser than `->`
            if let DeclName::Key(k) = &mut decl.name {
                if chained {
                    decl.mint_close = Some(link.span.hi as usize);
                } else {
                    k.span = Span::at(whole.lo as usize);
                }
            }
            let Some(id) = self.mint_stmt(next_id, link.span) else { return };
            out.push(Stmt {
                id,
                kind: StmtKind::Decl(decl),
                span: link.span,
                chained: if chained { Chained::Link } else { Chained::No },
            });
        }
        if let Some(mut c) = close {
            if seal_weld {
                let ops = welded(&joined, n - 1).map(|l| sig[l].0.clone());
                out.extend(self.weld_stmt(ops.collect(), c.span, c.span, Chained::Stuck, next_id));
            }
            if let (Some(rw), Some(ends)) = (c.round.take(), sealed) {
                let (from, to) = (sig[n - 1].0.clone(), sig[0].0.clone());
                out.extend(self.round_stmts(rw, &from, &to, ends, next_id));
                // the round's span stops at its word, and the line runs on through `close`
                if let Some(tail) = out.last_mut() {
                    tail.span = Span::new(tail.span.lo as usize, c.span.hi as usize);
                }
                return;
            }
            self.seal(c, left(n - 1), right(0), next_id, out);
        }
    }

    /// The statements the `-> close` sealing a chain states between its last link and its
    /// first; where it states none, the last statement's span grows over its words.
    fn seal(
        &mut self,
        c: Joint,
        last: Side,
        first: Side,
        next_id: &mut u32,
        out: &mut Vec<Stmt>,
    ) {
        let mut sealed = Vec::new();
        if c.sound {
            for k in 0..c.words.len() {
                let (w, args, wspan) = &c.words[k];
                let (span, how) = word_spelling(c.words.len(), *wspan, c.span, Fall::Close);
                sealed.extend(self.joint_stmt(
                    w,
                    args,
                    *wspan,
                    span,
                    last,
                    first,
                    true,
                    how,
                    next_id,
                ));
            }
        }
        if sealed.is_empty() {
            // `-> close` states nothing, so no statement owns its words; the last link's
            // span grows over them, or an append would land in the middle of the chain
            if let Some(tail) = out.last_mut() {
                tail.span = Span::new(tail.span.lo as usize, c.span.hi as usize);
            }
        } else {
            out.extend(sealed);
        }
    }

    /// Which joints a marker may thread: a `close` needs two links, and a marker an end on each
    /// side it can see — a joint that cannot is not sound, its statements skipped, and each
    /// link without ends said once however many markers reach it.
    fn judge_threads(&mut self, links: &[Link], joints: &mut [Joint], close: &mut Option<Joint>) {
        let n = links.len();
        if close.is_some() && n < 2 {
            self.errs.push(SynErr {
                span: links[0].span_of_name(),
                message: "a chain closes over at least two elements".to_string(),
            });
            if let Some(c) = close {
                c.sound = false;
            }
        }
        let mut endless = vec![false; n]; // reported once per link, however many markers reach it
        for k in 0..joints.len() + usize::from(close.as_ref().is_some_and(|c| c.sound)) {
            let (thread, li, ri) = match joints.get(k) {
                Some(j) => (j.thread, k, k + 1),
                None => (true, n - 1, 0),
            };
            if !thread {
                continue;
            }
            let mut sound = true;
            for side in [li, ri] {
                if links[side].kind().is_some_and(|k| k.ends().is_none()) {
                    if !endless[side] {
                        self.errs.push(SynErr {
                            span: links[side].span_of_name(),
                            message: format!(
                                "a corner joins lines and arcs; {} has no ends to thread",
                                links[side].kind().map(|k| k.a()).unwrap_or_else(|| "a thing".into())
                            ),
                        });
                        endless[side] = true;
                    }
                    sound = false;
                }
            }
            if !sound {
                match joints.get_mut(k) {
                    Some(j) => j.sound = false,
                    None => close.as_mut().expect("the close joint").sound = false,
                }
            }
        }
    }

    /// The relations a link's prefix words state over it (`horizontal line(…)`), each a
    /// statement of its own, one that may yet relate it to the link `before` saying so
    /// (`Program::unsettled`); `None` where a statement could not be numbered.  Taken out of the text,
    /// either leaves the joint's `->`, so both are `Chained::Prefix`.
    fn prefix_stmts(
        &mut self,
        link: &Link,
        ent: &Ref,
        before: Option<&Ref>,
        next_id: &mut u32,
        out: &mut Vec<Stmt>,
    ) -> Option<()> {
        for (k, (word, args)) in link.prefixes.iter().enumerate() {
            let sp = word.span;
            let ops = vec![ent.clone()];
            let lowered = self.lowered_word(sp);
            let rel = word_relation(word.clone(), Fixity::Prefix, ops, args.clone(), sp, lowered);
            let id = self.mint_stmt(next_id, sp)?;
            if let Some(before) = before.filter(|_| k < link.unsettled) {
                self.unsettled.push((id, before.clone()));
            }
            out.push(Stmt {
                id,
                kind: StmtKind::Relation(rel),
                span: sp,
                chained: Chained::Prefix,
            });
        }
        Some(())
    }

    /// The statement one joint states, where it states one — a plain corner states nothing.
    #[allow(clippy::too_many_arguments)]
    fn joint_stmt(
        &mut self,
        word: &str,
        args: &[OpArg],
        at: Span,
        span: Span,
        left: Side,
        right: Side,
        threaded: bool,
        chained: Chained,
        next_id: &mut u32,
    ) -> Option<Stmt> {
        let rel = self.joint_relation(word, args, at, left, right, threaded);
        let id = self.mint_stmt(next_id, span)?;
        Some(Stmt { id, kind: StmtKind::Relation(rel), span, chained })
    }

    /// One boundary link of an open joint, or the refusal that stops it: the joint threads the
    /// body's own declarations — a name-link's kind and boundary are its declaration's, one for
    /// every copy (`flatten::threads` reads them between two names) — and only a kind with ends
    /// threads.
    fn open_end(&mut self, link: &Link, back: bool, entry: bool) -> Option<OpenEnd> {
        let Some(kind) = link.kind() else {
            self.errs.push(SynErr {
                span: link.span_of_name(),
                message: format!(
                    "`{}` is declared elsewhere, and an open joint threads the body's own \
                     elements",
                    ref_text(&link.entity())
                ),
            });
            return None;
        };
        let Some((enters, leaves)) = walked(link, back) else {
            self.errs.push(SynErr {
                span: link.span_of_name(),
                message: format!(
                    "a corner joins lines and arcs; {} has no ends to thread",
                    kind.a()
                ),
            });
            return None;
        };
        let slot = if entry { enters } else { leaves };
        let declared = slot_ref(link, slot);
        let entity = link.entity();
        let boundary = match &declared {
            Some(r) => r.clone(),
            // the mint's own spelling: the dotted path *is* the anonymous child's name (§6.2)
            None => boundary_ref(entity.root.clone(), kind, slot),
        };
        Some(OpenEnd { kind, slot, declared: declared.is_some(), boundary, entity })
    }

    /// The two boundary links of a body's open joint, read while the links are in hand: what
    /// the weld needs of each.  `None` where the joint cannot stand, each refusal its own
    /// message — mirroring `thread`, whose corner this is, stated across the copy seam.
    fn open_ends(
        &mut self,
        at: Span,
        links: &[Link],
        back: &[bool],
        round: bool,
    ) -> Option<(OpenEnd, OpenEnd, OpenNamed)> {
        let fe = self.open_end(links.first()?, *back.first()?, true);
        let le = self.open_end(links.last()?, *back.last()?, false);
        let (fe, le) = (fe?, le?);
        // the shared point is named by at most one side: both declared name two different
        // points — copy i's exit and copy i+1's entry are different entities however alike
        // their leaves read — and welding them is the longhand's `coincident` to state
        let named = match (fe.declared, le.declared) {
            // a round's corner is no weld: both sides may name it, in agreement (`round_corner`)
            _ if round => OpenNamed::Neither,
            (true, true) => {
                self.errs.push(SynErr {
                    span: at,
                    message: format!(
                        "the joint names two points: `{}` leaves at `{}` and the next copy's \
                         `{}` arrives at `{}`",
                        ref_text(&le.entity),
                        ref_text(&le.boundary),
                        ref_text(&fe.entity),
                        ref_text(&fe.boundary)
                    ),
                });
                return None;
            }
            (true, false) => OpenNamed::First,
            (false, true) => OpenNamed::Last,
            (false, false) => OpenNamed::Neither,
        };
        Some((fe, le, named))
    }

    /// The open joint, settled: the boundary links' declaration statements are found among
    /// what the chain just emitted, and each word becomes the statement an in-chain joint's
    /// would — the right operand spelled through `next`, the flattener's own word for the
    /// sibling copy, so `-> tangent` gets the regular At-form and `-> angle(a)` the plain
    /// infix, per pair of copies.
    fn open_finish(
        &mut self,
        j: Joint,
        fe: OpenEnd,
        le: OpenEnd,
        named: OpenNamed,
        made: &[Stmt],
        next_id: &mut u32,
    ) {
        let Some((first_id, last_id)) = boundary_decls(made) else { return };
        let lref = le.entity.clone();
        let rref = under_root("next", &fe.entity, j.span);
        let mut stmts = Vec::new();
        for k in 0..j.words.len() {
            let (w, args, wspan) = &j.words[k];
            let (span, how) = word_spelling(j.words.len(), *wspan, j.span, Fall::Joint);
            stmts.extend(self.joint_stmt(
                w,
                args,
                *wspan,
                span,
                Side { ent: &lref, kind: Some(le.kind), end: Some(le.slot) },
                Side { ent: &rref, kind: Some(fe.kind), end: Some(fe.slot) },
                true,
                how,
                next_id,
            ));
        }
        self.open = Some(OpenJoint {
            stmts,
            words: j.words,
            last: OpenSide { stmt: last_id, kind: le.kind, slot: le.slot, boundary: le.boundary },
            first: OpenSide { stmt: first_id, kind: fe.kind, slot: fe.slot, boundary: fe.boundary },
            named,
            span: j.span,
            round: false,
        });
    }

    /// **The corner a round rounds** (#576), between line `li` (its exit) and line `ri` (its
    /// entry) — `ri` the next copy's first link where `next` (an open joint): the point the two
    /// were written meeting at, named by either side or both in agreement, which the round keeps
    /// as the virtual corner; each declared side's slot there given up, so each line ends at a
    /// point of its own, the arc's.  `None`, said, where the joint cannot round: a side that is
    /// no line, or a corner named twice over, or by a side declared elsewhere — whose end is its
    /// own point, and so the arc's.
    fn round_corner(
        &mut self,
        links: &mut [Link],
        back: &[bool],
        li: usize,
        ri: usize,
        next: bool,
        at: Span,
    ) -> Option<RoundEnds> {
        for side in [li, ri] {
            let sided = |k: &EntKind| matches!(k, EntKind::Line | EntKind::Arc);
            if let Some(k) = links[side].kind().filter(|k| !sided(k)) {
                self.errs.push(SynErr {
                    span: links[side].span_of_name(),
                    message: format!("a round rounds the corner where two lines or arcs meet, \
                        and this is {}", k.a()),
                });
                return None;
            }
        }
        // each side's own ends — a line's `p1` and `p2`, an arc's `start` and `end` (#962) — and
        // a side declared elsewhere a line's, its kind elaboration's to know
        let ends = |i: usize| links[i].kind().unwrap_or(EntKind::Line).ends().expect("ends");
        let (exit, entry) = (ends(li).exit, ends(ri).entry);
        let left = slot_ref(&links[li], exit);
        let right = slot_ref(&links[ri], entry).map(|r| match next {
            true => under_root("next", &r, at),
            false => r,
        });
        let corner = match (left, right) {
            (Some(l), Some(r)) if !refs_eq(&l, &r) => {
                // an arc whose other end names the corner is walked from its end, which a round
                // does not take: it walks a side as written, from its start
                let sides = [(li, ends(li).entry, &r), (ri, ends(ri).exit, &l)];
                let turned = sides.into_iter().find(|&(i, k, p)| {
                    links[i].kind() == Some(EntKind::Arc)
                        && slot_ref(&links[i], k).is_some_and(|q| refs_eq(&q, p))
                });
                let why = turned.map_or_else(String::new, |(i, _, _)| {
                    format!(": {}", round_walks(&links[i].entity()))
                });
                self.errs.push(SynErr {
                    span: at,
                    message: format!(
                        "the round's corner is named twice: `{}` leaves at `{}` and `{}` \
                         arrives at `{}`{why}",
                        ref_text(&links[li].entity()),
                        ref_text(&l),
                        ref_text(&links[ri].entity()),
                        ref_text(&r),
                    ),
                });
                return None;
            }
            (l, r) => l.or(r),
        };
        // the chain's other joint walks an arc beside the round from its end (#528): the round
        // would take the end the chain comes in by
        if let Some(i) = [li, ri].into_iter().find(|&i| back[i]) {
            self.errs.push(SynErr { span: at, message: round_walks(&links[i].entity()) });
            return None;
        }
        if let Some(c) = &corner {
            if let Some(side) = [li, ri].into_iter().find(|&i| links[i].kind().is_none()) {
                self.errs.push(SynErr {
                    span: links[side].span_of_name(),
                    message: format!(
                        "`{}` is declared elsewhere, so it ends at a point of its own, where the \
                         round touches it — the corner `{}` cannot be that point too: leave the \
                         corner unwritten, or declare both lines in the chain",
                        ref_text(&links[side].entity()),
                        ref_text(c),
                    ),
                });
                return None;
            }
        }
        let membership = [li, ri]
            .into_iter()
            .find_map(|i| match &links[i].body {
                LinkBody::Decl(d) => Some(d.membership.clone()),
                LinkBody::Ref(_) => None,
            })
            .unwrap_or_default();
        // each line ends at a point of its own now, where the arc touches it
        for (side, slot) in [(li, exit), (ri, entry)] {
            if let LinkBody::Decl(d) = &mut links[side].body {
                let mut named = None;
                if let Some(g) = d.children.get_mut(slot) {
                    if let Some(Kid::Ref(r)) = g.first() {
                        named = Some(r.clone());
                        g.clear();
                    }
                }
                if corner.is_some() {
                    d.rounded.push((slot, named));
                }
            }
        }
        let start = end_ref(&links[li], exit);
        let end = match next {
            true => under_root("next", &end_ref(&links[ri], entry), at),
            false => end_ref(&links[ri], entry),
        };
        Some(RoundEnds { corner, start, end, membership })
    }

    /// **The statements a round is sugar for** (#576): its arc, named or keyed, from the
    /// arriving line's end to the leaving line's start, carrying what it rounds
    /// (`Decl::round`); the radius it says; a tangency at each end, the point named; and where a
    /// corner was written, that point on both lines.  All of them the round's text and none
    /// deletable alone — a round goes as a link does.
    fn round_stmts(
        &mut self,
        rw: RoundWord,
        from: &Ref,
        to: &Ref,
        ends: RoundEnds,
        next_id: &mut u32,
    ) -> Vec<Stmt> {
        let at = rw.span;
        let (r, r_at) = rw.radius.clone();
        let arc = round_ref(&rw);
        let name = round_name(&rw);
        let keyed = rw.name.is_none();
        let mut d = Decl::point(name, [0.0; 2], None);
        d.kind = EntKind::Arc;
        d.children = vec![
            Vec::new(),
            vec![Kid::Ref(ends.start.clone())],
            vec![Kid::Ref(ends.end.clone())],
        ];
        d.seed = vec![0.0];
        d.seed_text = vec![None];
        d.membership = ends.membership.clone();
        d.mint_close = keyed.then_some(at.hi as usize);
        d.round = Some(Box::new(crate::syntax::Round {
            from: from.clone(),
            to: to.clone(),
            corner: ends.corner.clone(),
        }));
        let relation = |word: &str, fixity: Fixity, ops: Vec<Ref>, args: Vec<OpArg>| {
            let word = Name { text: word.to_string(), span: at };
            StmtKind::Relation(word_relation(word, fixity, ops, args, at, self.lowered_word(at)))
        };
        let touch = |p: &Ref| {
            vec![OpArg::Named(Name { text: "at".into(), span: at }, Arg::Ref(p.clone()))]
        };
        let mut kinds = vec![
            StmtKind::Decl(d),
            relation("radius", Fixity::Prefix, vec![arc.clone()], vec![OpArg::Dim(r, r_at)]),
            relation("tangent", Fixity::Infix, vec![arc.clone(), from.clone()], touch(&ends.start)),
            relation("tangent", Fixity::Infix, vec![arc.clone(), to.clone()], touch(&ends.end)),
        ];
        if let Some(c) = &ends.corner {
            for line in [from, to] {
                let ops = vec![c.clone(), line.clone()];
                kinds.push(relation("coincident", Fixity::Infix, ops, Vec::new()));
            }
        }
        let mut out = Vec::new();
        for kind in kinds {
            let Some(id) = self.mint_stmt(next_id, at) else { break };
            out.push(Stmt { id, kind, span: at, chained: Chained::Link });
        }
        out
    }

    /// An open joint's round, settled (#576): the statements a round in the chain would state,
    /// the leaving line spelled through `next` — and no weld, since the round's own arc joins
    /// the two copies.
    fn open_round(
        &mut self,
        j: Joint,
        fe: OpenEnd,
        le: OpenEnd,
        ends: RoundEnds,
        made: &[Stmt],
        next_id: &mut u32,
    ) {
        let Some((first_id, last_id)) = boundary_decls(made) else { return };
        let Some(rw) = j.round else { return };
        let to = under_root("next", &fe.entity, j.span);
        let stmts = self.round_stmts(rw, &le.entity, &to, ends, next_id);
        self.open = Some(OpenJoint {
            stmts,
            words: j.words,
            last: OpenSide { stmt: last_id, kind: le.kind, slot: le.slot, boundary: le.boundary },
            first: OpenSide { stmt: first_id, kind: fe.kind, slot: fe.slot, boundary: fe.boundary },
            named: OpenNamed::Neither,
            span: j.span,
            round: true,
        });
    }

    /// `a -> b` between two elements the chain names and does not declare (#35): a statement the
    /// flattener threads (`flatten::Walk::threads`), its word the marker — `ops` the two, and
    /// after them the links the marker runs through there (`welded`).
    fn weld_stmt(
        &mut self,
        ops: Vec<Ref>,
        at: Span,
        span: Span,
        chained: Chained,
        next_id: &mut u32,
    ) -> Option<Stmt> {
        let word = Name { text: crate::syntax::MARKER.to_string(), span: at };
        let rel =
            word_relation(word, Fixity::Infix, ops, Vec::new(), at, self.lowered_word(at));
        let id = self.mint_stmt(next_id, span)?;
        Some(Stmt { id, kind: StmtKind::Relation(rel), span, chained })
    }

    /// Resolve one threaded joint's shared point between link `li` (its exit) and link `ri`
    /// (its entry).  Whether it is left to the flattener: neither side names the point, and one
    /// is an element declared elsewhere, whose slots are its declaration's (#35).
    fn thread(&mut self, links: &mut [Link], back: &[bool], li: usize, ri: usize, at: Span) -> bool {
        // which slot each side threads through, where that side is declared here.  A link that
        // only *names* an element has no list to read or fill — its boundary is its own
        // declaration's business — so the declared side must say where the two meet, usually
        // by the existing element's own child (`(l := line(a, k.start)) -> tangent k`).
        // An arc both of whose ends are written may be entered at its end and left at its start
        // (#363 S4), which `walks` has read: elaboration draws it so (`entities::walked_back`)
        let exit = walked(&links[li], back[li]).map(|(_, exit)| exit);
        let entry = walked(&links[ri], back[ri]).map(|(entry, _)| entry);
        // a joint threads a *name*: it welds two links to one point, and only a name says
        // which (`slot_ref`'s rule).
        let slot = |i: usize, k: Option<usize>| k.and_then(|k| slot_ref(&links[i], k));
        let (left, right) = (slot(li, exit), slot(ri, entry));
        // Write a name into a declared side's boundary slot.  A side that only names an element
        // has no list to fill; and a name that already denotes exactly that slot — the link's
        // own dotted boundary, which a written-back chain uses to name the shared point — is
        // left alone rather than written over itself, which would be a reference with no floor.
        fn fill(link: &mut Link, slot: Option<usize>, r: Ref) {
            let Some(k) = slot else { return };
            if let (Some(kind), LinkBody::Decl(d)) = (link.kind(), &mut link.body) {
                if let [Seg::Field(f)] = r.path.as_slice() {
                    if r.root.text == d.name.key().text && f.text == boundary_name(kind, k) {
                        return;
                    }
                }
                d.children[k] = vec![Kid::Ref(r)];
            }
        }
        // Whether link `a` is built before link `b`: phase 2 builds per kind in declaration
        // order of `EntKind` (`primitives()` order), and within a kind in statement order,
        // which for a chain is link order.
        fn builds_first(a: &Link, ia: usize, b: &Link, ib: usize) -> bool {
            let ord = |l: &Link| l.kind().map(build_rank).unwrap_or(usize::MAX);
            (ord(a), ia) < (ord(b), ib)
        }
        match (left, right) {
            (Some(l), Some(r)) => {
                if !refs_eq(&l, &r) {
                    self.errs.push(SynErr {
                        span: at,
                        message: format!(
                            "the joint names two points: `{}` leaves at `{}` and `{}` arrives \
                             at `{}`",
                            ref_text(&links[li].entity()),
                            ref_text(&l),
                            ref_text(&links[ri].entity()),
                            ref_text(&r),
                        ),
                    });
                }
            }
            (Some(l), None) => {
                fill(&mut links[ri], entry, l);
            }
            (None, Some(r)) => {
                fill(&mut links[li], exit, r);
            }
            (None, None) => {
                // between two declarations the chain mints the point itself: the boundary of
                // the side built first is an anonymous child with a name — the dotted path
                // *is* the name (§6.2) — so the other side's slot is filled with exactly that
                // name.  The side built later takes the fill, so the name exists by the time
                // it resolves; a side that only names an element has no kind to read a
                // boundary field off here, so there the corner waits for its declaration.
                let lf = links[li].kind().zip(exit);
                let rf = links[ri].kind().zip(entry);
                match (lf, rf) {
                    (Some((lk, ls)), Some((rk, rs))) => {
                        if builds_first(&links[li], li, &links[ri], ri) {
                            let r = boundary_ref(links[li].entity().root, lk, ls);
                            fill(&mut links[ri], entry, r);
                        } else {
                            let r = boundary_ref(links[ri].entity().root, rk, rs);
                            fill(&mut links[li], exit, r);
                        }
                    }
                    _ => return true,
                }
            }
        }
        false
    }

    /// Lower a joint word for the operand kinds.  A threaded `tangent` is the regular form the
    /// core's table gives for the shared point (`constraints::tangency_at`), never chosen here.
    fn joint_relation(
        &self,
        word: &str,
        extra: &[OpArg],
        at: Span,
        left: Side,
        right: Side,
        threaded: bool,
    ) -> Relation {
        let Side { ent: lref, .. } = left;
        let Side { ent: rref, .. } = right;
        // A joint is the infix operator its word already is, written between two links instead
        // of between two names — so it makes the same `Written` a lone statement does, and
        // `program::constrain` settles both.  The chain contributes the one thing it knows and
        // the operator cannot: *which end* two links meet at.
        let written = |w: &str, ops: Vec<Ref>, args: Vec<OpArg>| {
            let word = Name { text: w.to_string(), span: at };
            word_relation(word, Fixity::Infix, ops, args, at, self.lowered_word(at))
        };
        let end = |w: &str| {
            vec![OpArg::Named(Name { text: "at".into(), span: at }, Arg::Word(w.to_string()))]
        };
        // no marker, no corner: the word is the ordinary infix operator between the two, as it
        // is between two names — for `tangent`, the well-conditioned bare pair, which is the
        // correct statement exactly when the two are separate
        if !threaded {
            return written(word, vec![lref.clone(), rref.clone()], extra.to_vec());
        }
        if word == "tangent" {
            // the joint knows the shared point — where the chain leaves one link and enters the next — so the
            // tangency is stated *at* it, in the regular form the core's one table says
            // (`constraints::tangency_at`).  A side that only names an element is a kind not
            // known yet: the declared side names the point, and elaboration refuses a name of a
            // kind the form does not take
            let touch = |s: Side| Touch { kind: s.kind, end: s.end };
            // a side with no ends has no form, and threads nothing, which `thread` has said already
            if let Some(t) = tangency_at(touch(left), touch(right)) {
                let (x, y) = if t.swap { (rref, lref) } else { (lref, rref) };
                let args = t.at.map_or_else(|| extra.to_vec(), end);
                return written(t.word, vec![x.clone(), y.clone()], args);
            }
        }
        written(word, vec![lref.clone(), rref.clone()], extra.to_vec())
    }
}
