//! Program and statement parsing with error recovery.

mod chains;
mod declarations;
mod definitions;
mod measured;
mod minimize;
mod relations;
mod scenario;
mod statements;

pub(crate) use declarations::{sweep_of, SweepParts, SWEPT_RETIRED};

use super::lexer::{lex, lex_at, Tok};
use super::words::{level_end, Brackets};
use super::names::write_ref;
use super::{
    seed_arg, Component, Decl, InBlock, Name, OpArg, OpenJoint, Program, Ref, Seg, Span, Stmt,
    SynErr, Use, MAX_STMTS, MAX_TEXT,
};

/// One `name: value` of a `hint(…)` clause, read but not yet resolved: the key, where it was
/// written, and the value exactly as `value_text` gave it back.
struct Hint {
    key: String,
    /// Where the key stands, so an unknown one is reported there rather than after its value.
    at: Span,
    value: Option<f64>,
    text: String,
    span: Span,
    /// `at: REF`, `toward: REF`, `along: REF`, `about: REF`, `dir: REF` — the keys whose value is
    /// a *reference* and not a number: a place, or a direction (§6.4).
    /// Read wherever the clause stands, since the grammar is the clause's own; which tables
    /// take one is the caller's question, and a declaration's is the only one that does.
    place: Option<Ref>,
}

impl From<Hint> for OpArg {
    /// A hint read from a `hint(…)` clause is a **seed** for the slot it names — the only thing
    /// such a clause can be (spec §4.3).  A pin is the same argument with `pinned` set, built
    /// where `==` is read instead.
    fn from(h: Hint) -> OpArg {
        OpArg::Slot {
            key: Name { text: h.key, span: h.at },
            arg: seed_arg(h.value, h.text, h.span, false),
        }
    }
}

/// Resource limits for parsing one source file, including nested bodies and chain expansion.
#[derive(Clone, Copy, Debug)]
pub struct ParseLimits {
    pub max_depth: usize,
    pub max_statements: usize,
}

impl Default for ParseLimits {
    fn default() -> Self {
        Self { max_depth: 32, max_statements: MAX_STMTS }
    }
}

struct P<'a> {
    src: &'a str,
    /// The offset `src` starts at: every span is from there (`parse_from`), so a text is read
    /// from `src` through `slice`, never by a span's own offsets.
    base: usize,
    limits: ParseLimits,
    statements: usize,
    exhausted: bool,
    /// How many points statements bind along curves so far (#74, `syntax::bound_key`).
    bound: u32,
    t: Vec<(Tok, Span)>,
    i: usize,
    errs: Vec<SynErr>,
    /// How many braced bodies are being read: a chain inside one may end mid-joint at the
    /// body's `}`, and a statement there ends at `}` as it would at a line break (issue #38).
    in_body: u32,
    /// Inside a `claim every t: …`, whose statements are claims with no `claim` before them.
    in_claims: bool,
    /// A body's trailing open joint, handed up from the chain that read it to the block whose
    /// body it ends.  A `component` or a trace block takes it too — to refuse it, since
    /// neither has a next copy to continue onto.
    open: Option<OpenJoint>,
    /// The `in PLANE { … }` headers read so far — handed to the `Program` at the end.
    in_blocks: Vec<InBlock>,
    /// `Program::frames`, as they are met.
    frames: Vec<InBlock>,
    /// Whether the statements being read are a component's (§6.7): an `in PLANE { … }` block
    /// may stand there, over a plane the component was handed, where in a root block it may
    /// not — a header buried in a root statement's span is a splice no deletion could compose.
    in_comp: bool,
    in_preview: bool,
    /// How many of the braced bodies being read are `in` blocks (#383): one nests in another.
    in_in: u32,
    /// The rates read in a relation's parentheses (#645), `angle(rate(m over u), l)`: handed to
    /// the relation as its operands' are.
    arg_rates: Vec<crate::syntax::RateOf>,
    /// The operand of a `solid(…)` written in place (#737), hoisted before the declaration is
    /// read (`statements::hoist_in_place`, where `next_id` is in hand) and taken by the
    /// declaration's child parser when it reaches the token the operand stood at (#745).
    hoisted: Option<Hoisted>,
    /// The faces written in place as arguments of a call being hoisted (#737), read but not yet
    /// minted: `Some` while such a call's arguments are read.
    faces: Option<Vec<(Decl, Span)>>,
    /// The sets written in place as a call's arguments (`Join(std.sets.Segment(a, b), cd)`, a set
    /// literal or another call), by the token each starts at: read as the key `hoist_in_place`
    /// gives what stands there, and hoisted there once the statement holding the call has
    /// `next_id` in hand (`statements::in_place_args`).
    in_place: Vec<usize>,
    /// The sets written in place that a quantifier runs over, by where each starts: what reads it,
    /// and how many tokens it is (`statements::head_in_place`).
    heads: std::collections::BTreeMap<u32, (Ref, usize)>,
    /// How each relation word the notation of sets was lowered to was written, by where the word
    /// starts (#783, `syntax::notation`): a relation read from one is `Written::lowered`.
    lowered: std::collections::BTreeMap<u32, crate::syntax::Lowered>,
    /// The relation words the file defines or imports (§9.9), which stand in a chain as the
    /// language's do.
    words: super::words::Words,
    /// `Program::unsettled`, as they are met.
    unsettled: Vec<(super::StmtId, Ref)>,
}

/// An operand written in place, already made its own statement (#745): the token it stood at,
/// the token past it, and the reference its host reads it by.
struct Hoisted {
    at: usize,
    past: usize,
    by: Ref,
}

/// `relative_to:` where a reading is written, retired (#383) for the reading's own observer.
const RELATIVE_TO: &str = "`relative_to:` is retired (#383): a reading names the frame it is \
    seen from beside the one it is under, `under: a, seen_from: b`";

/// Parse as much geometry as possible, reporting errors and resuming at statement terminators.
pub fn parse(src: &str) -> (Program, Vec<SynErr>) {
    parse_with_limits(src, ParseLimits::default())
}

/// Parse with explicit resource limits. Limits may be tightened, but not raised above defaults.
pub fn parse_with_limits(src: &str, limits: ParseLimits) -> (Program, Vec<SynErr>) {
    model_only(parse_at(src, 0, 0, limits))
}

/// Read a text whose spans are to start at `base` and whose statements are numbered from
/// `first_id` — the form a module is read in (`modules::link`), so that its spans and ids join
/// the document's without a second coordinate anywhere.  The tokens are moved to `base` as they
/// are read (`lex_at`), so reading a module costs its own length, whatever is linked before it.
pub fn parse_from(src: &str, base: usize, first_id: u32) -> (Program, Vec<SynErr>) {
    model_only(parse_at(src, base, first_id, ParseLimits::default()))
}

/// **A value's text read as a reference** (`std.z`, `f[0].p1`), or `None` where it is anything
/// else.  `at` is where the text starts in the program, so the reference's spans are its own: a
/// relation word's argument is kept as text (`word_args`), and one its word reads as an entity is
/// read here, where it is applied (#250).
pub(crate) fn reference_at(text: &str, at: usize) -> Option<Ref> {
    let (lexed, errs) = lex(text);
    if !errs.is_empty() {
        return None;
    }
    let mut st = P {
        src: text,
        base: 0,
        limits: ParseLimits::default(),
        statements: 0,
        exhausted: false,
        bound: 0,
        t: lexed.toks,
        i: 0,
        errs: Vec::new(),
        in_body: 0,
        in_claims: false,
        open: None,
        in_blocks: Vec::new(),
        frames: Vec::new(),
        in_comp: false,
        in_preview: false,
        in_in: 0,
        arg_rates: Vec::new(),
        hoisted: None,
        faces: None,
        in_place: Vec::new(),
        heads: Default::default(),
        lowered: Default::default(),
        words: Default::default(),
        unsettled: Vec::new(),
    };
    let mut r = st.refr()?;
    if !st.done() || !st.errs.is_empty() {
        return None;
    }
    let moved = |s: Span| Span::new(s.lo as usize + at, s.hi as usize + at);
    r.span = moved(r.span);
    r.root.span = moved(r.root.span);
    for seg in r.path.iter_mut() {
        if let Seg::Field(n) = seg {
            n.span = moved(n.span);
        }
    }
    Some(r)
}

/// What a statement or a clause of a drawing's is refused with in a model.
const PRESENTATION: &str = "presentation belongs in a Solvent Drawing (.svd) file; .sv files \
    specify geometry, constraints, and assertions";

fn model_only((p, mut errs): (Program, Vec<SynErr>)) -> (Program, Vec<SynErr>) {
    fn inline_classes(d: &crate::syntax::Decl, errs: &mut Vec<SynErr>) {
        for kid in d.children.iter().flatten() {
            if let crate::syntax::Kid::Face { decl, .. } = kid {
                if !decl.class.is_empty() {
                    errs.push(SynErr { span: decl.class_span,
                        message: "presentation belongs in a Solvent Drawing (.svd) file".into() });
                }
                inline_classes(decl, errs);
            }
        }
    }
    for st in p.stmts() {
        if let crate::syntax::StmtKind::Decl(d) = &st.kind { inline_classes(d, &mut errs); }
        let span = match &st.kind {
            crate::syntax::StmtKind::Decl(d) if !d.class.is_empty() => Some(d.class_span),
            crate::syntax::StmtKind::Relation(r) if !r.class.is_empty() => Some(r.class_span),
            crate::syntax::StmtKind::Relation(r) if r.place.is_some() => Some(r.place_span),
            crate::syntax::StmtKind::Instance(i) if !i.class.is_empty() => Some(i.span),
            _ => None,
        };
        if let Some(span) = span {
            errs.push(SynErr { span, message: PRESENTATION.into() });
        }
    }
    (p, errs)
}

fn parse_at(src: &str, base: usize, first_id: u32, limits: ParseLimits) -> (Program, Vec<SynErr>) {
    let mut p = Program::new();
    p.text = src.to_string();
    if src.len() > MAX_TEXT {
        return (
            p,
            vec![SynErr {
                span: Span::at(base),
                message: format!("a program may not be longer than {MAX_TEXT} bytes"),
            }],
        );
    }
    let (lexed, mut errs) = lex_at(src, base);
    // the notation of sets lowered to the forms read below, its retired spellings refused (#783)
    let low = super::notation::lower(lexed.toks);
    errs.extend(low.errs);
    let defaults = ParseLimits::default();
    let mut st = P {
        src,
        base,
        limits: ParseLimits {
            max_depth: limits.max_depth.min(defaults.max_depth),
            max_statements: limits.max_statements.min(defaults.max_statements),
        },
        statements: 0,
        exhausted: false,
        bound: 0,
        words: super::words::Words::of(&low.toks),
        unsettled: Vec::new(),
        t: low.toks,
        i: 0,
        errs,
        in_body: 0,
        in_claims: false,
        open: None,
        in_blocks: Vec::new(),
        frames: Vec::new(),
        in_comp: false,
        in_preview: false,
        in_in: 0,
        arg_rates: Vec::new(),
        hoisted: None,
        faces: None,
        in_place: Vec::new(),
        heads: Default::default(),
        lowered: low.words,
    };
    let mut body: Vec<Stmt> = Vec::new();
    let mut comps: Vec<Component> = Vec::new();
    let mut uses: Vec<Use> = Vec::new();
    let mut words: Vec<crate::syntax::WordDef> = Vec::new();
    let mut interfaces: Vec<crate::syntax::Interface> = Vec::new();
    let mut next_id = first_id;
    while !st.done() {
        st.skip_ends();
        if st.done() {
            break;
        }
        if st.peek_word("component") || st.part_ahead() {
            if !st.take_statement(st.here()) {
                break;
            }
            match st.component(&mut next_id) {
                Some(c) => comps.push(c),
                None => st.resync(),
            }
            continue;
        }
        // `interface Gear { … }` — a group's shape, named (§8.1 [0.84]), at the top as a
        // component is
        if st.peek_word("interface") {
            if !st.take_statement(st.here()) {
                break;
            }
            let at = st.i;
            match st.interface() {
                Some(f) => interfaces.push(f),
                None => {
                    st.i = at;
                    st.skip_block();
                    st.resync();
                }
            }
            continue;
        }
        if st.peek_word("preview") {
            let lo = st.here().lo as usize;
            if !st.take_statement(st.here()) { break; }
            if p.preview.is_some() {
                st.fail("a document has at most one `preview` block");
            }
            st.i += 1;
            st.in_preview = true;
            let got = st.braced_body(&mut next_id);
            st.in_preview = false;
            match got {
                Some((preview, joint)) => {
                    st.no_open_joint(joint, "a preview");
                    p.preview = Some(Span::new(lo, st.prev_hi()));
                    body.extend(preview);
                }
                None => st.resync(),
            }
            continue;
        }
        // `use engine.crank` — a module, named as a dotted path (§14.4).  At the top only: a
        // module is a set of components a document reads, and a body reads nothing but names.
        if st.peek_word("use") {
            if !st.take_statement(st.here()) {
                break;
            }
            match st.use_stmt() {
                Some(u) => uses.push(u),
                None => st.resync(),
            }
            continue;
        }
        // `a horizontal b := a level(v) b` — a relation word, defined at the top of a file as
        // a component is (§9.9)
        if let Some(fixity) = st.word_definition_ahead() {
            if !st.take_statement(st.here()) {
                break;
            }
            match st.word_definition(fixity, &mut next_id) {
                Some(d) => words.push(d),
                None => st.resync(),
            }
            continue;
        }
        // `curve name(` was a *family* until 0.11; a family is a component now (§6.5)
        if st.peek_word("curve") && matches!(st.t.get(st.i + 2).map(|(t, _)| t), Some(Tok::P('(')))
        {
            let span = st.here();
            st.errs.push(SynErr {
                span,
                message: "a curve family is a component now: write \
                          `component Name(c: circle, u: Angle) { … }` with the traced point \
                          inside it, and draw the curve as \
                          `e := trace(Name(c).point over u in (a, b))`"
                    .to_string(),
            });
            st.resync();
            continue;
        }
        if st.chain_or_one(&mut next_id, &mut body).is_none() {
            st.resync();
        }
    }
    p.next_stmt = next_id;
    p.in_blocks = std::mem::take(&mut st.in_blocks);
    p.frames = std::mem::take(&mut st.frames);
    p.unsettled = std::mem::take(&mut st.unsettled);
    p.uses = uses;
    p.words = words;
    p.interfaces = interfaces;
    // A file's root is its top-level statements, even when empty. A component definition is
    // reusable source, not an implicit instance with missing arguments when opened on its own.
    p.components = comps;
    p.components.push(Component {
        name: None,
        formals: Vec::new(),
        body,
        span: Span::new(base, base + src.len()),
        module: None,
        set: None,
        symmetric: Vec::new(),
        number: None,
    });
    let errs = std::mem::take(&mut st.errs);
    (p, errs)
}
impl<'a> P<'a> {
    fn take_statement(&mut self, span: Span) -> bool {
        if self.exhausted {
            return false;
        }
        if self.statements >= self.limits.max_statements {
            self.errs.push(SynErr {
                span,
                message: format!(
                    "a program may not hold more than {} statements",
                    self.limits.max_statements
                ),
            });
            self.exhausted = true;
            self.i = self.t.len();
            return false;
        }
        self.statements += 1;
        true
    }

    fn mint_stmt(&mut self, next_id: &mut u32, span: Span) -> Option<super::StmtId> {
        if !self.take_statement(span) {
            return None;
        }
        let Some(id) = next_id.checked_add(1) else {
            self.fail_at(span, "statement IDs exceed their supported range");
            self.exhausted = true;
            self.i = self.t.len();
            return None;
        };
        *next_id = id;
        Some(super::StmtId(id))
    }

    fn done(&self) -> bool {
        self.i >= self.t.len()
    }

    fn peek(&self) -> Option<&Tok> {
        self.t.get(self.i).map(|(t, _)| t)
    }

    fn here(&self) -> Span {
        self.t.get(self.i).map(|(_, s)| *s).unwrap_or(Span::at(self.end()))
    }

    /// The offset the text ends at.
    fn end(&self) -> usize {
        self.base + self.src.len()
    }

    /// The text from offset `lo` to `hi`, where it holds both.
    fn slice(&self, lo: usize, hi: usize) -> Option<&'a str> {
        self.src.get(lo.checked_sub(self.base)?..hi.checked_sub(self.base)?)
    }

    /// The source from an offset to wherever the last token ended.
    ///
    /// Clamped, because a run that consumed no tokens leaves the end *before* the start, and a
    /// reversed range is a panic — which on `wasm32-unknown-unknown` is an abort, so a program
    /// that is not a program would take the page with it.
    fn text_from(&self, from: usize) -> &'a str {
        let lo = from.clamp(self.base, self.end());
        let hi = self.prev_hi().clamp(lo, self.end());
        self.slice(lo, hi).unwrap_or("")
    }

    fn prev_hi(&self) -> usize {
        self.t.get(self.i.saturating_sub(1)).map(|(_, s)| s.hi as usize).unwrap_or(self.end())
    }

    fn bump(&mut self) -> Option<(Tok, Span)> {
        let v = self.t.get(self.i).cloned();
        if v.is_some() {
            self.i += 1;
        }
        v
    }

    fn eat_p(&mut self, c: char) -> bool {
        if self.peek() == Some(&Tok::P(c)) {
            self.i += 1;
            true
        } else {
            false
        }
    }

    fn want_p(&mut self, c: char) -> bool {
        if self.eat_p(c) {
            return true;
        }
        self.fail(&format!("expected `{c}`"));
        false
    }

    /// Consume a hint clause opener and return its start offset.
    /// Only numbers in this clause are writable seeds.
    fn eat_hint_clause(&mut self) -> Option<usize> {
        if self.peek_word("hint") && self.t.get(self.i + 1).map(|(t, _)| t) == Some(&Tok::P('(')) {
            let lo = self.t[self.i].1.lo as usize;
            self.i += 2;
            return Some(lo);
        }
        None
    }

    /// `hint(E)` — the one keyless clause, a single number's seed (an input's, a call's argument):
    /// `Some(None)` where no clause stands, `None` on one that does not close.
    fn hint_value(&mut self) -> Option<Option<(String, Span)>> {
        if self.eat_hint_clause().is_none() {
            return Some(None);
        }
        let (_, text, span) = self.value_text()?;
        self.want_p(')').then_some(Some((text, span)))
    }

    /// `name:` at the head of a slot — the label and nothing else, consumed.
    ///
    /// Matched through the reference and cloned only in the winning arm, the way `eat_word` is:
    /// this is asked once per argument and once per hint, and most of those asks say no.
    fn slot_label(&mut self) -> Option<String> {
        match (self.peek(), self.t.get(self.i + 1).map(|(t, _)| t)) {
            (Some(Tok::Ident(s)), Some(Tok::P(':'))) => {
                let s = s.clone();
                self.i += 2;
                Some(s)
            }
            _ => None,
        }
    }

    /// Read named hint values through the closing parenthesis. The caller validates
    /// which keys its construct accepts.
    ///
    /// A vector is read into its components, each keyed by the member it is: `(3, 4)` the
    /// point's own `x` and `y`, `dir: (1, 0, 0)` an axis's `dir.x`, `dir.y` and `dir.z` — so a
    /// component keeps the span a solve splices, and every table below reads members.
    fn hint_body(&mut self, eg: &str) -> Option<Vec<Hint>> {
        let mut out = Vec::new();
        while !self.eat_p(')') {
            let at = self.here();
            if self.tuple_ahead() {
                for (key, (value, text, span)) in self.vector("")? {
                    out.push(Hint { key, at, value, text, span, place: None });
                }
            } else {
                let Some(key) = self.member_label(Tok::P(':')) else {
                    self.fail(&format!("a hint names what it seeds: `hint({eg})`"));
                    return None;
                };
                // a direction given as geometry, `dir: up`, as against its numbers, `dir: (0,
                // 0, 1)`
                let dir = key == "dir" && !self.tuple_ahead();
                if dir || ["at", "toward", "along", "about"].contains(&key.as_str()) {
                    // a place, not a number — `at: pin`, `at: k` — so it is read as a
                    // reference; a pair of numbers is the point's own place, and says so
                    if !dir && self.peek() == Some(&Tok::P('(')) {
                        self.fail(&format!(
                            "`{key}:` names a place; a point's own is `hint((x, y))`"
                        ));
                        return None;
                    }
                    let r = self.refr()?;
                    let mut text = String::new();
                    write_ref(&mut text, &r);
                    out.push(Hint { key, at, value: None, text, span: r.span, place: Some(r) });
                } else if self.tuple_ahead() {
                    for (key, (value, text, span)) in self.vector(&key)? {
                        out.push(Hint { key, at, value, text, span, place: None });
                    }
                } else {
                    let (value, text, span) = self.value_text()?;
                    out.push(Hint { key, at, value, text, span, place: None });
                }
            }
            if !self.eat_p(',') && self.peek() != Some(&Tok::P(')')) {
                self.fail("expected `,` or `)`");
                return None;
            }
        }
        Some(out)
    }

    /// Whether a vector stands here: a parenthesis whose contents hold a comma at their own
    /// level — `(3, 4)` — as against a grouped expression, `(w + 2) / 3`.
    pub(super) fn tuple_ahead(&self) -> bool {
        if self.peek() != Some(&Tok::P('(')) {
            return false;
        }
        let j = level_end(&self.t, self.i + 1, self.t.len(), Brackets::Expr, |t| *t == Tok::P(','));
        matches!(self.t.get(j), Some((Tok::P(','), _)))
    }

    /// A vector, `(a, b)` or `(a, b, c)`, each component an expression as `value_text` reads
    /// one, keyed by the member it is: `x`, `y`, `z` under `key` (`dir.x`), or bare for `""`.
    pub(super) fn vector(&mut self, key: &str) -> Option<Vec<(String, (Option<f64>, String, Span))>> {
        let lo = self.here();
        self.want_p('(');
        let mut parts = Vec::new();
        loop {
            parts.push(self.value_text()?);
            if self.eat_p(')') {
                break;
            }
            if !self.want_p(',') {
                return None;
            }
        }
        if !(2..=3).contains(&parts.len()) {
            self.fail_at(Span::new(lo.lo as usize, self.prev_hi()), "a vector has two or three components");
            return None;
        }
        let member = |c: &str| if key.is_empty() { c.to_string() } else { format!("{key}.{c}") };
        Some(["x", "y", "z"].iter().zip(parts).map(|(c, p)| (member(c), p)).collect())
    }

    /// `name:` or `dir.x:` (with `Tok::EqEq` for `==`) at the head of a slot — the key and
    /// nothing else, consumed; a dotted key names one component of a vector the entity has.
    pub(super) fn member_label(&mut self, sep: Tok) -> Option<String> {
        let (key, past) = self.member_end(&sep)?;
        self.i = past;
        Some(key)
    }

    /// The same, read and not consumed: the key, and where the value after `sep` begins.
    pub(super) fn member_end(&self, sep: &Tok) -> Option<(String, usize)> {
        let mut j = self.i;
        let mut key = String::new();
        loop {
            let Some((Tok::Ident(s), _)) = self.t.get(j) else { return None };
            key.push_str(s);
            j += 1;
            match self.t.get(j) {
                Some((Tok::P('.'), _)) => {
                    key.push('.');
                    j += 1;
                }
                Some((t, _)) if t == sep => return Some((key, j + 1)),
                _ => return None,
            }
        }
    }

    fn eat_word(&mut self, w: &str) -> bool {
        if matches!(self.peek(), Some(Tok::Ident(s)) if s == w) {
            self.i += 1;
            true
        } else {
            false
        }
    }

    fn ident(&mut self) -> Option<Name> {
        match self.bump() {
            Some((Tok::Ident(s), span)) => Some(Name { text: s, span }),
            _ => {
                self.i = self.i.saturating_sub(1);
                self.fail("expected a name");
                None
            }
        }
    }

    fn fail(&mut self, msg: &str) {
        let span = self.here();
        self.fail_at(span, msg);
    }

    /// The same, at a span already read — a key whose value has since been consumed is reported
    /// where it was written and not where the parser has got to.
    fn fail_at(&mut self, span: Span, msg: &str) {
        // one message per position: a cascade after the first is noise
        if self.errs.last().map(|e| e.span.lo) != Some(span.lo) {
            self.errs.push(SynErr { span, message: msg.to_string() });
        }
    }

    fn skip_ends(&mut self) {
        while self.peek() == Some(&Tok::Nl) {
            self.i += 1;
        }
    }

    /// Past the next statement terminator, so one bad statement costs one statement.
    fn resync(&mut self) {
        while !self.done() && self.peek() != Some(&Tok::Nl) {
            self.i += 1;
        }
        self.skip_ends();
    }

    fn number(&mut self) -> Option<f64> {
        let neg = if self.eat_p('-') {
            true
        } else {
            self.eat_p('+');
            false
        };
        match self.bump() {
            Some((Tok::Num(v), _)) => Some(if neg { -v } else { v }),
            _ => {
                self.i = self.i.saturating_sub(1);
                self.fail("expected a number");
                None
            }
        }
    }

    /// A value written where a number goes.  Plain digits come back as the number they are;
    /// anything else — `Rr`, `R + m`, `tau / N` — comes back as text for expansion to work out
    /// against the parameters in scope.
    fn value_text(&mut self) -> Option<(Option<f64>, String, Span)> {
        let (text, span) = self.raw_until(|t| *t == Tok::P(','), "expected a number")?;
        Some((text.parse::<f64>().ok().filter(|v| v.is_finite()), text, span))
    }

    /// The source from here up to what ends it outside every bracket — `stop`, a closing bracket
    /// (a brace as well, where a block written on one line ends) or the line's end
    /// (`words::level_end`) — as written, trimmed; `what` is said where nothing is written.
    pub(super) fn raw_until(&mut self, stop: impl Fn(&Tok) -> bool, what: &str)
        -> Option<(String, Span)> {
        let from = self.here().lo as usize;
        // a scan begun past the tokens ends where it began
        self.i = level_end(&self.t, self.i, self.t.len(), Brackets::All, stop).max(self.i);
        let text = self.text_from(from).trim().to_string();
        if text.is_empty() {
            self.fail(what);
            return None;
        }
        Some((text, Span::new(from, self.prev_hi())))
    }

    /// A reference, `a.b[k].c` — or one turned round (#1897), `-std.x`, the opposite of the axis or
    /// the line it names.  Every place that names something reads it here, so a sign is read
    /// alike in them all; that what it stands before has a direction is the flattener's to say
    /// (`flatten::opposites`).
    fn refr(&mut self) -> Option<Ref> {
        if self.peek() == Some(&Tok::P('-')) {
            let lo = self.here().lo as usize;
            self.i += 1;
            let bracketed = self.eat_p('(');
            let mut r = self.refr()?.opposite();
            if bracketed && !self.want_p(')') {
                return None;
            }
            r.span = Span::new(lo, self.prev_hi());
            return Some(r);
        }
        let root = self.ident()?;
        let lo = root.span.lo as usize;
        let mut path = Vec::new();
        loop {
            if self.eat_p('.') {
                path.push(Seg::Field(self.ident()?));
            } else if self.eat_p('[') {
                let (text, _) = self.expr_until(']')?;
                if !self.want_p(']') {
                    return None;
                }
                path.push(Seg::Index(text));
            } else {
                break;
            }
        }
        Some(Ref { root, path, span: Span::new(lo, self.prev_hi()) })
    }

    /// The source up to `end` at the top bracket level, as written.
    fn expr_until(&mut self, end: char) -> Option<(String, Span)> {
        self.expr_until_or(end, None)
    }

    /// `expr_until(')')`, stopping as well at the word `word` at the top bracket level — an
    /// integrand ends at its `over`.
    fn expr_until_word(&mut self, word: &str) -> Option<(String, Span)> {
        self.expr_until_or(')', Some(word))
    }

    fn expr_until_or(&mut self, end: char, word: Option<&str>) -> Option<(String, Span)> {
        let stop = |t: &Tok| match t {
            Tok::P(c) => *c == end,
            Tok::Ident(w) => word == Some(w.as_str()),
            _ => false,
        };
        self.raw_until(stop, "expected an expression")
    }

    /// Whether a call from token `i` is all there is of the statement: `length(l)`, and no operand
    /// after it for a relation to read.
    fn measured_whole(&self, i: usize) -> bool {
        let at = |k: usize| self.t.get(k).map(|(t, _)| t);
        if !matches!((at(i), at(i + 1)), (Some(Tok::Ident(_)), Some(Tok::P('(')))) {
            return false;
        }
        let mut open = 0;
        for k in i + 1.. {
            match at(k) {
                Some(Tok::P('(')) => open += 1,
                Some(Tok::P(')')) => {
                    open -= 1;
                    if open == 0 {
                        return matches!(at(k + 1), None | Some(Tok::Nl) | Some(Tok::P(';' | '}')));
                    }
                }
                None => return false,
                _ => {}
            }
        }
        false
    }

    /// Whether the statement being read stands at the top of the document, or in its
    /// `preview`, whose statements are the root's: what a `param` and a `scenario` must.
    fn at_document_top(&self) -> bool {
        !self.in_comp && self.in_body <= u32::from(self.in_preview)
    }

    fn peek_word(&self, w: &str) -> bool {
        matches!(self.peek(), Some(Tok::Ident(s)) if s == w)
    }

    fn end_of_stmt(&mut self) {
        if self.done() || self.peek() == Some(&Tok::Nl) {
            return;
        }
        // inside a braced body the closing `}` ends a statement as a line break does — so
        // `cycle 4 { length(50) line -> angle(90) }` is writable on the one line it is
        // about — and the brace is left standing, being the body's to consume
        if self.in_body > 0 && self.peek() == Some(&Tok::P('}')) {
            return;
        }
        self.fail("more on this line than the statement wanted");
    }
}
