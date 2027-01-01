//! The few words and types the model shares with the language, defined below both.
//!
//! A bound's direction (`Cmp`), a body word (`BodyWord`), where a statement was written (`Span`),
//! the classes a declaration carries (`Classes`) and the spelling helpers every message uses
//! (`num`, `snake`, `one_of`, and `public_path`, an instance's name as a document writes it) are
//! read by the model, the constraints and the solids as much as by the parser.  They live here,
//! depending on nothing, so the solver does not import the parser to name them; `syntax`
//! re-exports each (`style` re-exports `Classes`, `program` `public_path`), and the language
//! reads them there.

/// A half-open byte range into the program text.
///
/// Bytes, not characters: the front end slices the same `&str` the core parsed, and a UTF-8
/// boundary is the only thing the two ever have to agree about.  Line and column are *not* stored
/// — `syntax::line_col` computes them on demand, so there is nothing to keep in step.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct Span {
    pub lo: u32,
    pub hi: u32,
}

impl Span {
    pub fn new(lo: usize, hi: usize) -> Span {
        Span { lo: lo as u32, hi: hi as u32 }
    }

    /// The empty span at `at`: where something not written would go.
    pub fn at(at: usize) -> Span {
        Span::new(at, at)
    }

    pub fn slice(self, text: &str) -> &str {
        text.get(self.lo as usize..self.hi as usize).unwrap_or("")
    }

    pub fn contains(self, off: u32) -> bool {
        self.lo <= off && off < self.hi
    }

    pub fn len(self) -> u32 {
        self.hi.saturating_sub(self.lo)
    }

    pub fn is_empty(self) -> bool {
        self.len() == 0
    }
}

/// Which way a bound runs (§9.6).  Closed, every one: a solution may stand on its edge.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cmp {
    /// `>= d`
    Ge,
    /// `<= d`
    Le,
    /// `in: (a, b)`
    In,
}

impl Cmp {
    /// As written, and as a document stores it.
    pub fn text(self) -> &'static str {
        match self {
            Cmp::Ge => ">=",
            Cmp::Le => "<=",
            Cmp::In => "in",
        }
    }

    pub fn of(text: &str) -> Option<Cmp> {
        [Cmp::Ge, Cmp::Le, Cmp::In].into_iter().find(|c| c.text() == text)
    }

    /// The other way: a bound on a measure, read on its negative.  `None` for an interval, which
    /// is either side of it.
    pub fn turned(self) -> Option<Cmp> {
        match self {
            Cmp::Ge => Some(Cmp::Le),
            Cmp::Le => Some(Cmp::Ge),
            Cmp::In => None,
        }
    }
}

/// Which side of the body rule a statement fills.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodyWord {
    /// `boss union cyl` — material.
    Union,
    /// `bore cut cyl` — the body rule's subtraction (§6.9). Relations are folded into
    /// the stock body after declarations are built.
    Cut,
    /// `tip common cyl` — the body rule's intersection: the body keeps what it has in common
    /// with every solid stated so.  Through 0.84 the word was `bound` (#270).
    Common,
}

impl BodyWord {
    /// The word as written, or `None` for one that is not a body word.
    pub fn parse(w: &str) -> Option<BodyWord> {
        [BodyWord::Union, BodyWord::Cut, BodyWord::Common].into_iter().find(|b| b.as_str() == w)
    }

    /// The primitive the word is defined over (#783 P3): whether it is a disjunct of the body's
    /// set (`B or { p | p in x }`) rather than a conjunct, and whether its membership is `not in`.
    pub fn joined(self) -> (bool, bool) {
        match self {
            BodyWord::Union => (true, false),
            BodyWord::Cut => (false, true),
            BodyWord::Common => (false, false),
        }
    }

    /// The word a primitive is, by `joined`'s two answers; `None` for `B or { p | p not in x }`.
    pub fn of_joined(or: bool, not: bool) -> Option<BodyWord> {
        [BodyWord::Union, BodyWord::Cut, BodyWord::Common].into_iter()
            .find(|b| b.joined() == (or, not))
    }

    pub fn as_str(self) -> &'static str {
        match self {
            BodyWord::Union => "union",
            BodyWord::Cut => "cut",
            BodyWord::Common => "common",
        }
    }
}

/// `PointOnLine` → `point_on_line`.  A run of capitals stays together, so `K33`-shaped names do
/// not come apart, though none of the 32 has one.
pub fn snake(name: &str) -> String {
    let mut out = String::with_capacity(name.len() + 4);
    let cs: Vec<char> = name.chars().collect();
    for (i, &c) in cs.iter().enumerate() {
        if c.is_ascii_uppercase() {
            let starts_word = i > 0
                && (!cs[i - 1].is_ascii_uppercase()
                    || cs.get(i + 1).is_some_and(|n| n.is_ascii_lowercase()));
            if starts_word {
                out.push('_');
            }
            out.push(c.to_ascii_lowercase());
        } else {
            out.push(c);
        }
    }
    out
}

/// `point_on_line` → `PointOnLine`, the inverse of `snake` on every name the registry holds —
/// which `tests/syntax.rs` checks for all 32 rather than assuming.
pub fn camel(name: &str) -> String {
    let mut out = String::with_capacity(name.len());
    let mut up = true;
    for c in name.chars() {
        if c == '_' {
            up = true;
        } else if up {
            out.extend(c.to_uppercase());
            up = false;
        } else {
            out.push(c);
        }
    }
    out
}

/// `x` or `y`; `start`, `end` or `p1` — the words a key will take, as a reader reads a list.
/// Every refusal that names a vocabulary comes through here, so two of them cannot punctuate the
/// same list differently (issue #48, item 4).
pub fn one_of(words: &[&str]) -> String {
    match words {
        [] => "nothing".to_string(),
        [a] => format!("`{a}`"),
        [rest @ .., last] => {
            let head: Vec<String> = rest.iter().map(|w| format!("`{w}`")).collect();
            format!("{} or `{last}`", head.join(", "))
        }
    }
}

/// `a`, `a and b`, `a, b and c` — every item, as a reader reads a list: `one_of`'s sibling, so
/// the words that list what holds punctuate it one way.
pub fn all_of<S: AsRef<str>>(items: &[S]) -> String {
    match items {
        [] => "nothing".to_string(),
        [a] => a.as_ref().to_string(),
        [rest @ .., last] => {
            let head: Vec<&str> = rest.iter().map(AsRef::as_ref).collect();
            format!("{} and {}", head.join(", "), last.as_ref())
        }
    }
}

/// The classes a declaration carries, in the order they were written: `class ghost heavy`.
///
/// Several, because one costs nothing now and forecloses nothing: on a conflicting property the
/// later class wins, so `class ghost heavy` is a ghost drawn thick.
///
/// **Tags, to the model** (#409, step 5).  An entity and a constraint carry their classes as
/// names and nothing else: what a class looks like is the sheet's (`style::Sheet`), resolved by
/// `style`, and nothing that solves, diagnoses or decomposes reads one.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Classes(pub Vec<String>);

impl Classes {
    pub fn one(name: &str) -> Classes {
        Classes(vec![name.to_string()])
    }

    pub fn has(&self, name: &str) -> bool {
        self.0.iter().any(|c| c == name)
    }

    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    /// Add or remove one class, keeping the order of the rest — which is what decides a
    /// conflicting property, so a toggle must not reshuffle them.
    pub fn set(&mut self, name: &str, on: bool) {
        match (on, self.has(name)) {
            (true, false) => self.0.push(name.to_string()),
            (false, true) => self.0.retain(|c| c != name),
            _ => {}
        }
    }
}

/// A number as text: shortest round-trip, which is what a document needs.
///
/// Never `json::fmt_g` — that rounds for display, and a value rounded on the way out is a drawing
/// that moved because somebody looked at it.
pub fn num(v: f64) -> String {
    if !v.is_finite() {
        // a document should never hold one, and printing `inf` would produce a program that does
        // not parse; 0 is wrong in a way somebody will notice, which is the point
        return "0".to_string();
    }
    // a negative zero is zero: `-0` is a number nobody wrote, and an inverted map makes them
    if v == 0.0 {
        return "0".to_string();
    }
    format!("{v}")
}

/// How the segment opens that says which `in` a given body is read under (#993, `{place}#in[f].
/// bracket`, the flattener's `keys::stood`): the drawing's own bookkeeping, which `public_path`
/// leaves out.
pub const STOOD: &str = "#in[";

/// The number of an application in the key a word's use makes (`#17.u0.`, `flatten::keys`): told
/// from a block's copy (`#17.0.`), which is an index a reader writes.
pub fn application_of(part: &str) -> Option<&str> {
    part.strip_prefix('u').filter(|n| is_number(n))
}

fn is_number(s: &str) -> bool {
    !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit())
}

/// What the opposite of an axis or a line (`-std.x`, #1897) is known by past what it is of: a
/// segment, and an ending of a key, that no source can write.
pub const OPPOSITE: &str = "#opposite";

/// Internal block identity is not part of a drawing reference. `#statement.copy.name`
/// becomes `name[copy]`, which survives inserting or reordering unrelated statements; a copy of a
/// block within a block's copy has an index of each, the outermost first (`#3.0.#7.1.drill` is
/// `drill[0][1]`, [0.322]).  A word's application on the way (`#17.u0.`) is no block and adds
/// none; where nothing else does, its number is the index (`#17.u1.filled` is `filled[1]`).  The
/// name a solid's faces are routed by too (`SolidE::written`, #760), but for a named use's label
/// (`rim#17.0.taken`), which is the name the document gave it: `rim.taken`.
pub fn public_path(name: &str) -> String {
    path_of(name, true)
}

/// `public_path`, each named use's label left with its statement (`rim#17.0`): what the route of
/// a face through a body reads (`solid::step_between`), and no reader is shown.
pub fn written_path(name: &str) -> String {
    path_of(name, false)
}

/// The path a reader is told `name` by, or `None` where it has none the document can say: a part
/// the language made for itself (`rail.#srun`, a mapped face's `sec#2`).
pub fn said_path(name: &str) -> Option<String> {
    Some(public_path(name)).filter(|p| !p.is_empty() && !p.contains('#'))
}

/// `said_path` of each of `keys`, no two alike: where two blocks of one scope make one name, no
/// index says which is meant, and each past the first is numbered (`a[0].x (2)`), in the order
/// their statements are written.
pub fn told_apart(keys: &[&str]) -> Vec<Option<String>> {
    let mut order: Vec<usize> = (0..keys.len()).collect();
    order.sort_by_cached_key(|&i| written_order(keys[i]));
    let mut taken: std::collections::BTreeMap<String, usize> = Default::default();
    let mut said = vec![None; keys.len()];
    for i in order {
        let Some(path) = said_path(keys[i]) else { continue };
        let k = taken.entry(path.clone()).or_default();
        *k += 1;
        said[i] = Some(if *k == 1 { path } else { format!("{path} ({k})") });
    }
    said
}

/// A key in the order of the statements in it: its numbers by value, so `#9.` before `#10.`.
fn written_order(key: &str) -> Vec<(u64, String)> {
    key.split('#').map(|part| {
        let end = part.find(|c: char| !c.is_ascii_digit()).unwrap_or(part.len());
        (part[..end].parse().unwrap_or(0), part[end..].to_string())
    }).collect()
}

/// The label of a named use's key (`rim#17`, `flatten::keys::labelled`).
fn label_of(part: &str) -> Option<&str> {
    part.split_once('#').filter(|(l, id)| !l.is_empty() && is_number(id)).map(|(l, _)| l)
}

fn path_of(name: &str, labels: bool) -> String {
    // an axis or a line turned round (#1897), by the sign it is written with — and its image, in
    // a mirrored instance, as what it is the image of
    if let Some((of, past)) = name.split_once(OPPOSITE) {
        let of = of.strip_suffix("#image").unwrap_or(of);
        return format!("-{}{}", path_of(of, labels), past.strip_prefix("#image").unwrap_or(past));
    }
    let block = |part: &str| part.strip_prefix('#').is_some_and(is_number);
    let mut parts = name.split('.');
    let mut path = Vec::new();
    let (mut copies, mut applied) = (Vec::new(), None);
    while let Some(part) = parts.next() {
        if block(part) {
            match parts.next() {
                Some(k) => match application_of(k) {
                    Some(n) => applied = Some(n),
                    None => copies.push(k),
                },
                None => {}
            }
            continue;
        }
        if part.starts_with(STOOD) {
            continue;
        }
        if copies.is_empty() {
            copies.extend(applied);
        }
        applied = None;
        // a label is followed by which of the use's applications it is: a mapped face's edge
        // (`sec#2`) is not, and is no label
        let label = label_of(part)
            .filter(|_| labels && parts.clone().next().is_some_and(is_number));
        let mut said = label.unwrap_or(part).to_string();
        for k in copies.drain(..) {
            said.push_str(&format!("[{k}]"));
        }
        // the first application is the name's own, and a further one is told apart
        if let Some(n) = label.and_then(|_| parts.next()).filter(|n| *n != "0") {
            said.push_str(&format!("[{n}]"));
        }
        path.push(said);
    }
    path.join(".")
}

/// Whether the public path `name` is `asked` or something under it: `cyl` reaches `cyl.pivot.x`,
/// and `drill`, written without an index, each copy (`drill[1]`, `drill[0][1]`).  Some of a nested
/// copy's indices name nothing: `drill[1]` never reaches `drill[1][0]` ([0.322]).
pub fn reaches(name: &str, asked: &str) -> bool {
    name.strip_prefix(asked).is_some_and(|r| r.is_empty() || r.starts_with('.')
        || (r.starts_with('[') && !asked.ends_with(']')))
}

/// **An index short of a nested copy's** ([0.322]): where a name of `asked` has fewer indices than
/// the blocks it is made in, or more, what a refusal says of it, each copy among `names` (public
/// paths) by its full name.  `None` where that is not what is wrong with it.
pub fn misindexed<'n>(asked: &str, names: impl Iterator<Item = &'n str>) -> Option<String> {
    let names: Vec<&str> = names.collect();
    // each name's first index: `row[0].hole[1]` is wrong at `row` or at `row[0].hole`
    asked.match_indices('[').filter(|(at, _)| !asked[..*at].ends_with(']'))
        .find_map(|(at, _)| misindexed_at(asked, at, &names))
}

/// `misindexed` of the name whose indices begin at `at`.
fn misindexed_at(asked: &str, at: usize, names: &[&str]) -> Option<String> {
    let name = &asked[..at];
    let step = |s: &str| at + s[at..].find('.').unwrap_or(s.len() - at);
    let depth = |s: &str| s[at..].matches('[').count();
    let head = &asked[..step(asked)];
    let mut copies: Vec<&str> = Vec::new();
    for n in names.iter().filter(|n| n.strip_prefix(name).is_some_and(|t| t.starts_with('['))) {
        let copy = &n[..step(n)];
        if !copies.contains(&copy) {
            copies.push(copy);
        }
    }
    let deepest = copies.iter().map(|c| depth(c)).max()?;
    if copies.iter().any(|c| depth(c) == depth(head)) {
        return None;
    }
    const SAID: usize = 12;
    let more = copies.len().saturating_sub(SAID);
    let listed = copies.iter().take(SAID).map(|c| format!("`{c}`")).collect::<Vec<_>>().join(", ");
    let more = if more > 0 { format!(" and {more} more") } else { String::new() };
    Some(match deepest {
        1 => format!("`{name}` is made in one block and takes one index: {listed}{more}"),
        n => format!("`{name}` is made in {n} blocks, one within another, and takes an index of \
                      each, the outermost first: {listed}{more}"),
    })
}

/// The names there are, as a refusal of one that is none lists them: `, here `ab`, `bc`` — the
/// first few, and that there are more — or nothing where there are none.
pub fn here<S: AsRef<str>>(names: &[S]) -> String {
    const MOST: usize = 8;
    let said: Vec<String> = names.iter().take(MOST).map(|n| format!("`{}`", n.as_ref())).collect();
    match names.len() {
        0 => String::new(),
        n if n > MOST => format!(", here {} and {} more", said.join(", "), n - MOST),
        _ => format!(", here {}", said.join(", ")),
    }
}

/// **A face's key as a reader is told it** (#993 stage 2): its `public_path` — unless it names a
/// face no written path reaches: of a body a file gives (`part.bracket.#given4`,
/// `model::GIVEN_FACE`; stage 3 chooses one by what it is, never by an index), or a mapped
/// section's edge the source names twice (`part.sec#2`).  That is `` a face of `part.bracket` ``,
/// the path up to it, all a reader can write of it.  A path is unquoted (`face_quoted` quotes it).
pub fn face_said(key: &str) -> String {
    let path = public_path(key);
    unwritten_face(&path).unwrap_or(path)
}

/// `face_said`, a path in backticks: what a refusal names a face by.
pub fn face_quoted(key: &str) -> String {
    let path = public_path(key);
    unwritten_face(&path).unwrap_or_else(|| format!("`{path}`"))
}

/// **Several faces' keys as a reader is told them**: each path once, quoted, and the faces no path
/// reaches counted by the body they are of (`` 2 faces of `part.bracket` ``), where each said by
/// itself would be one phrase over again.
pub fn faces_quoted<S: AsRef<str>>(keys: &[S]) -> Vec<String> {
    let mut each: Vec<(String, usize)> = Vec::new();
    let mut seen = std::collections::BTreeSet::new();
    for key in keys.iter().map(AsRef::as_ref).filter(|&k: &&str| seen.insert(k)) {
        let said = face_quoted(key);
        match each.iter_mut().find(|(s, _)| *s == said) {
            Some((_, n)) => *n += 1,
            None => each.push((said, 1)),
        }
    }
    each.into_iter().map(|(said, n)| match said.strip_prefix("a face").filter(|_| n > 1) {
        Some(of) => format!("{n} faces{of}"),
        None => said,
    }).collect()
}

fn unwritten_face(path: &str) -> Option<String> {
    let at = path.split_once('#')?.0;
    Some(at.rsplit_once('.').map_or("a face".into(), |(of, _)| format!("a face of `{of}`")))
}

/// Where `path` names a face of a body a file gives (`bracket.#given4`, `part.bracket.#given0`),
/// the path up to it, never empty: what a reader can write of it.
pub fn given_face(path: &str) -> Option<&str> {
    let at = path.find(&format!(".{}", crate::model::GIVEN_FACE))?;
    (at > 0).then(|| &path[..at])
}

/// **A message with every key in it said by its public path** (#948): each word that is a key
/// a block made (`#71.u0.#7.1.taken.round`, a statement's id and a copy's, then the name) or holds
/// one (`p.#7.1.peg`, a copy's within an instance, #387) said as `public_path` says it
/// (`taken[1].round`, `p.peg[1]`) — what a kernel names a face by, or a refusal a solid
/// its name is shared by (`Sketch::solid_said`), shown where the document is read.  A key is `#`,
/// digits and a dot, then more of a name; an issue's number (`#218`) is none and stays.  A number
/// of a face family's station is said as its section writes it (`#f0.s` is `s` and a component's
/// `part.one.#f0.s` is `part.one.s`, `model::station_prefix`), and a set's surface as a reference does (`plate.far#surface` is
/// `plate.far.surface`).  A set written in place has no name, and is called that (`` `#s382` ``).
pub fn public_words(message: &str) -> String {
    if !message.contains('#') {
        return message.to_string();
    }
    let word = |c: char| c.is_ascii_alphanumeric() || matches!(c, '_' | '.' | '#' | '[' | ']');
    // a part of a path that is a statement's id, `#71`, with more of the path after it
    let keyed = |token: &str| {
        let mut parts = token.split('.').peekable();
        let mut found = false;
        while let Some(part) = parts.next() {
            let id = part.strip_prefix('#').is_some_and(is_number);
            found |= (id || label_of(part).is_some()) && parts.peek().is_some();
        }
        found
    };
    // `token` with no family's station in it, `#f0.` or a component's `part.one.#f0.`
    let unstationed = |token: &str| {
        let mut parts = token.split('.').peekable();
        let mut kept = Vec::new();
        while let Some(part) = parts.next() {
            let station = part.strip_prefix("#f").is_some_and(is_number);
            if !(station && parts.peek().is_some()) {
                kept.push(part);
            }
        }
        kept.join(".")
    };
    let mut out = String::with_capacity(message.len());
    let mut rest = message;
    while let Some(at) = rest.find(word) {
        out.push_str(&rest[..at]);
        rest = &rest[at..];
        let len = rest.find(|c: char| !word(c)).unwrap_or(rest.len());
        let token = rest[..len].trim_end_matches('.');
        let plain = unstationed(token);
        let said = plain.as_str();
        let surface = said.strip_suffix("#surface").filter(|s| !s.is_empty())
            .map(|s| format!("{s}.surface"));
        let said = surface.as_deref().unwrap_or(said);
        let public = match keyed(said) {
            true => public_path(said),
            false if said != token => said.to_string(),
            false => String::new(),
        };
        // a set written in place, or one of a name's copies written so (`#s166[0]`)
        let unnamed = token.strip_prefix("#s").is_some_and(|t| match t.split_once('[') {
            Some((n, copy)) => is_number(n) && copy.strip_suffix(']').is_some_and(is_number),
            None => is_number(t),
        });
        if unnamed && out.ends_with('`') && rest[token.len()..].starts_with('`') {
            out.pop();
            out.push_str("the set written here");
            rest = &rest[token.len() + 1..];
            continue;
        }
        // (a key with no name after it, `#34.0`, has no path to be said by)
        out.push_str(if public.is_empty() { token } else { &public });
        out.push_str(&rest[token.len()..len]);
        rest = &rest[len..];
    }
    out.push_str(rest);
    out
}

// Object file schema.
crate::record!(Classes { 0 });
crate::choice!(Cmp { Ge, Le, In });
impl crate::archive::Wire for Span {
    fn put(&self, out: &mut Vec<u8>) -> Option<()> { (self.lo, self.hi).put(out) }
    fn get(r: &mut crate::archive::Reader<'_>) -> Option<Self> {
        let (lo, hi) = r.read::<(u32, u32)>()?;
        if hi == 0 && lo == 0 { return Some(Self::default()) }
        Some(Self { lo: lo.checked_add(r.source_base)?, hi: hi.checked_add(r.source_base)? })
    }
    crate::whole!();
}
crate::choice!(BodyWord { Union, Cut, Common });
