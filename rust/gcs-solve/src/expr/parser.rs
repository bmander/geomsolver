//! Tokenize and parse dimension expressions and unit notation.

use super::{Ast, Cmp, Cond, Op, Parsed, FUNCTIONS, MAX_DEPTH, MAX_TEXT, MEASURES, OF_FACES};
use crate::units::{unit, Dim, Units};

/// What a literal's number is a number *of*, so a power after it can be its unit's (#905).
/// The word before the direction a distance is measured along.
const ALONG: &str = "along";

#[derive(Clone, Copy, Debug, PartialEq)]
enum Of {
    /// A bare number, `3` or `3 1/2`: a power after it is the number's.
    Bare,
    /// A number of one unit, `10mm`, `6"`, `3 1/2in`: the number as written and one of the unit
    /// in the document's units, so `10mm^3` is ten of `(1mm)^3`, as SI writes `10 mm³`.
    Unit(f64, f64),
    /// Feet and inches, `1' 6"`: a length of two units, so a power after it is no one unit's.
    FeetInches,
}

#[derive(Clone, Debug, PartialEq)]
enum Tok {
    Num(f64, Dim, Of),
    Ident(String),
    Op(char),
    /// `+/-`, before a number's limits (#1898).
    Within,
    Pow,
    LParen,
    RParen,
    Comma,
    /// `every b in S:`'s, which only a set of faces' condition reads (#993).
    Colon,
    /// A comparison, which only a condition reads (`parse_condition_in`); in a number it stops
    /// the parse where it stands.
    Cmp(Cmp),
    End,
}

/// Whole digits from `i`, the number they write, `i` left after them.
fn digits(chars: &[char], i: &mut usize) -> Option<f64> {
    let start = *i;
    while chars.get(*i).is_some_and(|c| c.is_ascii_digit()) {
        *i += 1;
    }
    chars[start..*i].iter().collect::<String>().parse::<f64>().ok()
}

/// Whether a unit starts at `i`: a foot or inch mark, or a word `suffix` reads as one.
fn unit_at(chars: &[char], i: usize) -> bool {
    let word = chars[i..].iter().take_while(|c| c.is_ascii_alphabetic()).collect::<String>();
    matches!(chars.get(i), Some('\'' | '"')) || unit(&word).is_some()
}

/// The fraction the whole number `whole`, ending at `from`, is written with — what it comes to,
/// its denominator (a caller refuses a zero) and where it ends:
/// * a mixed number's `n/d` across a space, `3 1/2`;
/// * the whole number over whole digits written tight with a unit straight after, a fraction
///   of the unit, `3/16"` or `1/2deg` (#1056).
///
/// `None` for anything else, which leaves the tokens to be read the ordinary way: `3 x/2` is
/// three, x, over two, `3 1 / 2` the juxtaposition it looks like, and `31/2`, a bare `3/16`,
/// `3/16.5"` and `3 / 16"` divisions.
fn fraction(chars: &[char], whole: f64, from: usize) -> Option<(f64, f64, usize)> {
    let mut i = from;
    while chars.get(i).is_some_and(|c| c.is_whitespace()) {
        i += 1;
    }
    let mixed = i > from;
    // mixed, the whole number and a fraction after it; tight, the whole number is the numerator
    let (base, num) = if mixed { (whole, digits(chars, &mut i)?) } else { (0.0, whole) };
    if chars.get(i) != Some(&'/') {
        return None;
    }
    i += 1;
    let den = digits(chars, &mut i)?;
    // a decimal point means this was no fraction after all; tight, only a unit makes it one
    if chars.get(i) == Some(&'.') || !(mixed || unit_at(chars, i)) {
        return None;
    }
    Some((base + num / den, den, i))
}

/// Parse a numeric unit suffix, including feet/inches and mixed fractions.
/// Convert to document units and retain the dimension for type checking, and what the number is
/// a number of (`Of`), which a power after the literal reads.
fn suffix(chars: &[char], i: &mut usize, v: f64, units: Units) -> Result<(f64, Dim, Of), String> {
    // `'` and `"` are punctuation, not words, so they are read here rather than from the table
    let mark = |c: Option<&char>| match c {
        Some('\'') => unit("ft"),
        Some('"') => unit("in"),
        _ => None,
    };
    if let Some(u) = mark(chars.get(*i)) {
        *i += 1;
        let mut total = units.convert(v, u);
        let mut of = Of::Unit(v, units.convert(1.0, u));
        // feet *and* inches: the second half across a space, in the smaller unit
        let mut j = *i;
        while chars.get(j).is_some_and(|c| c.is_whitespace()) {
            j += 1;
        }
        if j > *i {
            if let Some((inches, end)) = inch_part(chars, j) {
                total += units.convert(inches, unit("in").expect("in"));
                of = Of::FeetInches;
                *i = end;
            }
        }
        return Ok((total, Dim::LENGTH, of));
    }
    // a word: `mm`, `deg`, …  Only immediately after the digits — `2 mm` is a juxtaposition and
    // not a unit, the same rule the mark above follows.
    let start = *i;
    let mut j = *i;
    while chars.get(j).is_some_and(|c| c.is_ascii_alphabetic()) {
        j += 1;
    }
    if j == start {
        return Ok((v, Dim::SCALAR, Of::Bare));
    }
    let word: String = chars[start..j].iter().collect();
    match unit(&word) {
        Some(u) => {
            *i = j;
            let one = units.convert(1.0, u);
            Ok((units.convert(v, u), u.dim, Of::Unit(v, one)))
        }
        // not a unit: it is a name, and `2r` is two times r as it always was
        None => Ok((v, Dim::SCALAR, Of::Bare)),
    }
}

/// The inches half of `1' 6 3/16"` — digits, optionally a fraction, then the inch mark.
/// `None` for anything else, which leaves the tokens to be read the ordinary way.
fn inch_part(chars: &[char], from: usize) -> Option<(f64, usize)> {
    let mut i = from;
    let start = i;
    while chars.get(i).is_some_and(|c| c.is_ascii_digit() || *c == '.') {
        i += 1;
    }
    if i == start {
        return None;
    }
    let mut v: f64 = chars[start..i].iter().collect::<String>().parse().ok()?;
    // `6 3/16"`, and `1/2"` alone (#1056), whose fraction must be of the inch the mark says
    if !chars[start..i].contains(&'.') {
        if let Some((value, den, end)) = fraction(chars, v, i) {
            if den == 0.0 {
                return None;
            }
            v = value;
            i = end;
        }
    }
    (chars.get(i) == Some(&'"')).then(|| (v, i + 1))
}

/// Whether a number starts at `i`: a digit, or a point before one (`.5`).
fn number_at(chars: &[char], i: usize) -> bool {
    chars.get(i).is_some_and(|c| c.is_ascii_digit())
        || (chars.get(i) == Some(&'.') && chars.get(i + 1).is_some_and(|d| d.is_ascii_digit()))
}

/// The literal starting at `i` — digits, a fraction, a unit — as one token, `i` left after it.
fn number(chars: &[char], i: &mut usize, units: Units) -> Result<Tok, String> {
    let start = *i;
    while chars.get(*i).is_some_and(|&c| c.is_ascii_digit() || c == '.') {
        *i += 1;
    }
    if chars.get(*i).is_some_and(|&c| c == 'e' || c == 'E') {
        let mut j = *i + 1;
        if chars.get(j).is_some_and(|&c| c == '+' || c == '-') {
            j += 1;
        }
        if chars.get(j).is_some_and(|c| c.is_ascii_digit()) {
            *i = j;
            while chars.get(*i).is_some_and(|c| c.is_ascii_digit()) {
                *i += 1;
            }
        }
    }
    let s: String = chars[start..*i].iter().collect();
    let mut v: f64 = s.parse().map_err(|_| format!("bad number `{s}` at {}", start + 1))?;
    // `3 1/2` is three and a half and `3/16"` three sixteenths of an inch, the way a drawing
    // writes them.  Only a whole number takes a fraction: `3.5/2` is still a division.
    if !s.contains(['.', 'e', 'E']) {
        if let Some((value, den, end)) = fraction(chars, v, *i) {
            if den == 0.0 {
                return Err(format!("`/0` in the fraction at {}", start + 1));
            }
            v = value;
            *i = end;
        }
    }
    // a unit on the number — `80mm`, `45deg`, `1' 6 3/16"`.  A *space* is what tells the
    // readings apart, which is the rule `fraction` already keeps: `1' 6"` is one literal for the
    // same reason `3 1/2` is.
    let (v, d, of) = suffix(chars, i, v, units)?;
    Ok(Tok::Num(v, d, of))
}

/// How long the literal starting `text` is, in bytes — `80mm`, `3 1/2`, `3/16"`, `1' 6 3/16"`,
/// each whole — or `None` where no number starts it.  What a reader that splits a text around its
/// numbers asks (`syntax`'s measured claims), so the rule of what is one literal stays here.
pub fn literal_len(text: &str) -> Option<usize> {
    let chars: Vec<char> = text.chars().collect();
    let mut i = 0;
    if !number_at(&chars, 0) {
        return None;
    }
    number(&chars, &mut i, Units::default()).ok()?;
    Some(text.char_indices().nth(i).map_or(text.len(), |(b, _)| b))
}

/// The `)` of the `(` at `open`, and the commas between them that are the call's own.
pub fn call_ends(text: &str, open: usize) -> Option<(usize, Vec<usize>)> {
    let (mut depth, mut commas) = (0usize, Vec::new());
    for (i, c) in text[open..].char_indices() {
        match c {
            '(' | '[' | '{' => depth += 1,
            ')' | ']' | '}' => {
                depth -= 1;
                if depth == 0 {
                    return Some((open + i, commas));
                }
            }
            ',' if depth == 1 => commas.push(open + i),
            _ => {}
        }
    }
    None
}

/// The dimension of the type an argument is written as being of (`#as.Length.…`, `AS`).
pub(super) fn given_dim(ty: &str) -> Dim {
    match ty {
        "Length" => Dim::LENGTH,
        "Angle" => Dim::ANGLE,
        _ => crate::units::Quantity::parse(ty).map_or(Dim::SCALAR, |q| q.dim()),
    }
}

/// A name of an expression, by where it stands in the text, in bytes.
pub struct NameAt {
    pub lo: usize,
    pub hi: usize,
    /// The `(` after it, where it is called.
    pub call: Option<usize>,
}

/// Every name in `text`, as the lexer reads one: never a number's unit.  A text that is no
/// expression is read as far as its names go.
pub fn names_in(text: &str) -> Vec<NameAt> {
    let chars: Vec<char> = text.chars().collect();
    let mut bytes: Vec<usize> = text.char_indices().map(|(b, _)| b).collect();
    bytes.push(text.len());
    let (mut i, mut out) = (0, Vec::new());
    while i < chars.len() {
        if number_at(&chars, i) {
            let from = i;
            if number(&chars, &mut i, Units::default()).is_err() {
                i = i.max(from + 1);
            }
        } else if let Some(end) = super::names::name_at(&chars, i, super::names::LEXER) {
            let open = end + chars[end..].iter().take_while(|c| c.is_whitespace()).count();
            let call = (chars.get(open) == Some(&'(')).then(|| bytes[open]);
            out.push(NameAt { lo: bytes[i], hi: bytes[end], call });
            i = end;
        } else {
            i += 1;
        }
    }
    out
}

/// Past the `]` of the index opening at `i`, or `None` where none does or it is left open.
fn index_at(chars: &[char], i: usize) -> Option<usize> {
    if chars.get(i) != Some(&'[') {
        return None;
    }
    let mut deep = 0;
    chars[i..].iter().position(|c| {
        deep += (*c == '[') as i32 - (*c == ']') as i32;
        deep == 0
    }).map(|k| i + k + 1)
}

fn tokenize(text: &str, units: Units, faces: bool) -> Result<Vec<(Tok, usize)>, String> {
    let chars: Vec<char> = text.chars().collect();
    let mut out = Vec::new();
    let mut i = 0;
    while i < chars.len() {
        let c = chars[i];
        let at = i;
        if c.is_whitespace() {
            i += 1;
            continue;
        }
        // a text written over several lines keeps the comments between them
        if c == '/' && matches!(chars.get(i + 1), Some('/' | '*')) {
            let line = chars[i + 1] == '/';
            i += 2;
            while i < chars.len() && !(line && chars[i] == '\n')
                && !(!line && chars[i] == '*' && chars.get(i + 1) == Some(&'/')) {
                i += 1;
            }
            i += if line { 0 } else { 2 };
            continue;
        }
        if number_at(&chars, i) {
            out.push((number(&chars, &mut i, units)?, at));
            continue;
        }
        // A name may begin with `#`: a block copy's prefix (`#3.0.`) is what the flattener puts
        // in front of a name declared inside a `cycle` or a `repeat`, so a dimension named in
        // one — or an unbound formal of an instance in one — is `#3.0.w`, and the graph has to
        // read it.  The digits and dots after the `#` are the copy's, so they are part of the
        // name here where `3.0` alone would be a number.  A dot *between* identifier characters
        // is part of the name: `c.center.x` is one coordinate a curve is written over, not a
        // name and a decimal point.  Only there — `a.5` and a trailing `a.` are left alone, so
        // `.5` is still the number it always was.  A copy's key may also stand *inside* a path
        // (`side.#282.0.small`, the absolute name a measurement's argument resolves to).
        if let Some(end) = super::names::name_at(&chars, i, super::names::LEXER) {
            let mut name: String = chars[i..end].iter().collect();
            i = end;
            // a face condition's names are references, and an index is part of one: `tops[1]`,
            // `plate.hole[1].side`.  A number's text has no index, so elsewhere `[` is refused
            while let Some(close) = if faces { index_at(&chars, i) } else { None } {
                name.extend(chars[i..close].iter().filter(|c| !c.is_whitespace()));
                i = close;
                let on = chars.get(i) == Some(&'.');
                if let Some(end) = if on { super::names::name_at(&chars, i + 1, super::names::LEXER) }
                    else { None } {
                    name.extend(&chars[i..end]);
                    i = end;
                }
            }
            out.push((Tok::Ident(name), at));
            continue;
        }
        i += 1;
        let t = match c {
            '+' if chars.get(i) == Some(&'/') && chars.get(i + 1) == Some(&'-') => {
                i += 2;
                Tok::Within
            }
            // read as a sum of a negative, `20mm +- 0.1mm` was 19.9mm without a word (#1898)
            '+' if chars.get(i) == Some(&'-') => return Err(format!(
                "`+-` at {}: a number's limits are written `+/-`, `20mm +/- 0.1mm`, and a \
                 difference `-`", at + 1)),
            '\u{b1}' => return Err(format!(
                "`\u{b1}` at {}: a number's limits are written `+/-`, `20mm +/- 0.1mm`", at + 1)),
            '+' | '-' | '/' => Tok::Op(c),
            '*' => {
                if chars.get(i) == Some(&'*') {
                    i += 1;
                    Tok::Pow
                } else {
                    Tok::Op('*')
                }
            }
            '^' => Tok::Pow,
            // a comparison; a lone `=` or `!` is nothing the language writes
            '<' | '>' | '=' | '!' if matches!(c, '<' | '>') || chars.get(i) == Some(&'=') => {
                let eq = chars.get(i) == Some(&'=');
                i += eq as usize;
                Tok::Cmp(match (c, eq) {
                    ('<', false) => Cmp::Lt,
                    ('<', true) => Cmp::Le,
                    ('>', false) => Cmp::Gt,
                    ('>', true) => Cmp::Ge,
                    ('=', _) => Cmp::Eq,
                    _ => Cmp::Ne,
                })
            }
            '(' => Tok::LParen,
            ')' => Tok::RParen,
            ',' => Tok::Comma,
            // a face's, or the direction a distance is measured along (`atom`)
            ':' if faces || matches!(out.last(), Some((Tok::Ident(w), _)) if w == ALONG) => {
                Tok::Colon
            }
            _ => return Err(format!("unexpected `{c}` at {}", at + 1)),
        };
        out.push((t, at));
    }
    out.push((Tok::End, chars.len()));
    Ok(out)
}

struct Parser<'a> {
    toks: Vec<(Tok, usize)>,
    pos: usize,
    depth: usize,
    /// Whether what a face is measured by is read (`OF_FACES`).
    faces: bool,
    units: Units,
    /// Whether a condition is being read, where a comparison and what joins two may follow a
    /// number.
    asking: bool,
    /// How deep the whole number stands that may be given its limits (`limited`); 0 where none.
    limited: usize,
    /// Whether a name alone stands for a condition (`parse_named_in`).
    named: &'a dyn Fn(&str) -> bool,
    /// The text, where a condition over every face of a set keeps its own of it.
    text: Vec<char>,
}

/// What a condition written where a value stands is told (#1855): `hit := k == 3 or k == 4`.
const NO_VALUE: &str = "a comparison is a condition and not a value, alone or with `and`, `or` and \
    `not`: write it where it is asked, in a `when`, an `if(…)` or a `claim`";

impl Parser<'_> {
    fn peek(&self) -> &Tok {
        &self.toks[self.pos].0
    }

    fn here(&self) -> usize {
        self.toks[self.pos].1 + 1
    }

    fn next(&mut self) -> Tok {
        let t = self.toks[self.pos].0.clone();
        if self.pos + 1 < self.toks.len() {
            self.pos += 1;
        }
        t
    }

    fn enter(&mut self) -> Result<(), String> {
        self.depth += 1;
        if self.depth > MAX_DEPTH {
            return Err("expression nested too deeply".to_string());
        }
        Ok(())
    }

    fn leave(&mut self) {
        self.depth -= 1;
    }

    /// The word `w` (`and`, `or`, `not`), taken if it is next.
    fn word(&mut self, w: &str) -> bool {
        if matches!(self.peek(), Tok::Ident(s) if s == w) {
            self.next();
            true
        } else {
            false
        }
    }

    /// A text that is a condition whole.
    fn condition(&mut self) -> Result<Cond, String> {
        self.asking = true;
        self.cond()
    }

    /// A condition: `or` binds loosest, then `and`, then `not`, then a comparison.
    fn cond(&mut self) -> Result<Cond, String> {
        self.enter()?;
        let mut lhs = self.conj()?;
        while self.word("or") {
            let rhs = self.conj()?;
            lhs = Cond::Or(Box::new(lhs), Box::new(rhs));
        }
        self.leave();
        Ok(lhs)
    }

    fn conj(&mut self) -> Result<Cond, String> {
        let mut lhs = self.negation()?;
        while self.word("and") {
            let rhs = self.negation()?;
            lhs = Cond::And(Box::new(lhs), Box::new(rhs));
        }
        Ok(lhs)
    }

    fn negation(&mut self) -> Result<Cond, String> {
        self.enter()?;
        // `not w in A` is retired (#783) for `w not in A`, membership's own negation
        let retired = matches!(self.peek(), Tok::Ident(s) if s == "not")
            && matches!(self.toks.get(self.pos + 1).map(|t| &t.0), Some(Tok::Ident(_)))
            && matches!(self.toks.get(self.pos + 2).map(|t| &t.0),
                        Some(Tok::Ident(w)) if w == "in");
        if retired {
            return Err(format!("`not w in A` is retired (#783): a name not among another's is \
                `w not in A`, at {}", self.here()));
        }
        let r = if self.word("not") {
            Cond::Not(Box::new(self.negation()?))
        } else if self.faces && matches!((self.peek(), self.toks.get(self.pos + 1)),
                                         (Tok::Ident(w), Some((Tok::Ident(_), _))) if w == "every") {
            self.every()?
        } else {
            self.comparison()?
        };
        self.leave();
        Ok(r)
    }

    /// `every b in S: COND`, the condition reading on as far as one goes: to the end of the text or
    /// the `)` it stands in.
    fn every(&mut self) -> Result<Cond, String> {
        let from = self.toks[self.pos].1;
        self.next();
        let name = |p: &mut Parser<'_>, after: &str| match p.next() {
            Tok::Ident(n) => Ok(n),
            t => Err(format!("expected a name after `{after}`, not `{}`: a condition asked of \
                              every face of a set is `every b in S.faces: …`", tok_text(&t))),
        };
        let bound = name(self, "every")?;
        if bound.contains(['.', '[']) {
            return Err(format!("`every {bound}` names each face in turn, so it is one new name: \
                                `every b in S.faces: …`"));
        }
        if !self.word("in") {
            return Err(format!("expected `in` after `every {bound}` at {}: `every {bound} in S.faces: …`",
                               self.here()));
        }
        let of = name(self, "in")?;
        if *self.peek() != Tok::Colon {
            return Err(format!("expected `:` after `every {bound} in {of}` at {}: what each is to \
                                meet follows it", self.here()));
        }
        self.next();
        let cond = Box::new(self.cond()?);
        let to = self.toks[self.pos].1;
        let text: String = self.text[from..to].iter().collect();
        Ok(Cond::Every { name: bound, of, cond, text: text.trim_end().to_string() })
    }

    /// Two numbers and how they compare, or a condition in parentheses.  A `(` may open either —
    /// `(a + b) > c`, `(a > 0 or b > 0) and …` — so the comparison is tried first and the
    /// parenthesised condition after it, and of two failures the one that read further is said.
    fn comparison(&mut self) -> Result<Cond, String> {
        let (start, depth) = (self.pos, self.depth);
        let compared = self.compared();
        let Err(first) = compared else { return compared };
        if self.toks[start].0 != Tok::LParen {
            return Err(first);
        }
        let reached = self.pos;
        self.pos = start + 1;
        self.depth = depth;
        let inner = self.cond().and_then(|c| {
            if *self.peek() != Tok::RParen {
                return Err(format!("expected `)` at {}", self.here()));
            }
            self.next();
            Ok(c)
        });
        match inner {
            Ok(c) => Ok(c),
            Err(e) if self.pos > reached => Err(e),
            Err(_) => Err(first),
        }
    }

    fn compared(&mut self) -> Result<Cond, String> {
        // `c in B` (#267): a name among the things another names, `a meets b` (#625): two
        // faces sharing a point, and `a parallel l` (#763): a face lying along a direction, which
        // only the elaborator can tell — so both sides are names, and neither is arithmetic
        if let (Tok::Ident(x), Some(Tok::Ident(w))) =
            (self.peek().clone(), self.toks.get(self.pos + 1).map(|t| &t.0))
        {
            // `w not in A` (#783): a name not among the things another names
            let not = w == "not"
                && matches!(self.toks.get(self.pos + 2).map(|t| &t.0),
                            Some(Tok::Ident(i)) if i == "in");
            let along = super::Along::of_word(w);
            if not || w == "in" || w == "meets" || along.is_some() {
                let w = if not { "not in".to_string() } else { w.clone() };
                self.next();
                self.next();
                if not {
                    self.next();
                }
                // (a face lies along an axis whichever way that runs, `a parallel -std.x`, #1897)
                let (_, open) = if along.is_some() { self.signs() } else { (false, 0) };
                let Tok::Ident(y) = self.peek().clone() else {
                    return Err(format!("expected a name after `{x} {w}` at {}", self.here()));
                };
                self.next();
                self.closed(open)?;
                return Ok(match along {
                    Some(along) => Cond::Along(along, x, y),
                    None if not => Cond::Not(Box::new(Cond::In(x, y))),
                    None if w == "in" => Cond::In(x, y),
                    None => Cond::Meets(x, y),
                });
            }
        }
        let lhs = self.expr()?;
        let Tok::Cmp(op) = *self.peek() else {
            if matches!(&lhs, Ast::Var(n) if (self.named)(n)) {
                return Ok(Cond::Cmp(Cmp::Eq, lhs.clone(), lhs));
            }
            return Err(format!(
                "expected a comparison (`<`, `<=`, `>`, `>=`, `==` or `!=`), `in`, `meets`, \
                 `parallel` or `perpendicular` at {}",
                self.here()
            ));
        };
        self.next();
        let rhs = self.expr()?;
        if let Tok::Cmp(_) = self.peek() {
            return Err(format!(
                "a comparison is between two numbers: write `a < b and b < c`, not a chain, at {}",
                self.here()
            ));
        }
        Ok(Cond::Cmp(op, lhs, rhs))
    }

    fn expr(&mut self) -> Result<Ast, String> {
        self.enter()?;
        let mut lhs = self.term()?;
        loop {
            let op = match self.peek() {
                Tok::Op('+') => Op::Add,
                Tok::Op('-') => Op::Sub,
                _ => break,
            };
            self.next();
            let rhs = self.term()?;
            lhs = Ast::Bin(op, Box::new(lhs), Box::new(rhs));
        }
        // a comparison, or what joins two, after a number that no condition reads (#1855)
        let joins = |t: &Tok| matches!(t, Tok::Cmp(_))
            || matches!(t, Tok::Ident(w) if w == "and" || w == "or");
        if !self.asking && joins(self.peek()) {
            return Err(NO_VALUE.to_string());
        }
        if *self.peek() == Tok::Within && self.depth != self.limited {
            return Err(super::limits::NOT_WHOLE.to_string());
        }
        self.leave();
        Ok(lhs)
    }

    /// A whole number, and the limits it may be given: `20mm +/- 0.1mm`, `25mm +/- (0mm, 0.021mm)`,
    /// which bind looser than any arithmetic.
    fn limited(&mut self) -> Result<Ast, String> {
        self.limited = self.depth + 1;
        let a = self.expr()?;
        if *self.peek() != Tok::Within {
            return Ok(a);
        }
        self.next();
        // `(lo, hi)`: a comma at the parentheses' own depth tells a pair from `(0.1mm)`
        let mut depth = 0;
        let pair = *self.peek() == Tok::LParen && self.toks[self.pos..].iter()
            .take_while(|(t, _)| {
                depth += (*t == Tok::LParen) as i32 - (*t == Tok::RParen) as i32;
                depth > 0
            })
            .scan(0, |d, (t, _)| {
                *d += (*t == Tok::LParen) as i32 - (*t == Tok::RParen) as i32;
                Some(*d == 1 && *t == Tok::Comma)
            })
            .any(|c| c);
        let within = if pair {
            self.next();
            let lo = self.expr()?;
            self.next();
            let hi = self.expr()?;
            if self.next() != Tok::RParen {
                return Err("the limits after `+/-` are one number or two, the lower first: \
                            `25mm +/- (0mm, 0.021mm)`".to_string());
            }
            Ast::Within(Box::new(a), Some(Box::new(lo)), Box::new(hi))
        } else {
            Ast::Within(Box::new(a), None, Box::new(self.expr()?))
        };
        if *self.peek() == Tok::Within {
            return Err("a number is given its limits once".to_string());
        }
        Ok(within)
    }

    /// `#off.bore(0mm, 0.021mm, 25mm)` past its `(` (`Ast::Off`): how far a number with limits is
    /// from what it is stated as.
    fn off(&mut self, name: &str) -> Result<Ast, String> {
        let mut read = [0.0; 3];
        for (k, v) in read.iter_mut().enumerate() {
            let sign = if *self.peek() == Tok::Op('-') { self.next(); -1.0 } else { 1.0 };
            let (n, end) = (self.next(), self.next());
            let want = if k < 2 { Tok::Comma } else { Tok::RParen };
            match n {
                Tok::Num(n, _, _) if end == want => *v = sign * n,
                _ => return Err(format!("`{}` is no name", super::limits::OFF)),
            }
        }
        let [lo, hi, stated] = read;
        Ok(Ast::Off(super::Limits { name: name.to_string(), stated, lo, hi }))
    }

    fn term(&mut self) -> Result<Ast, String> {
        let mut lhs = self.unary()?;
        loop {
            let op = match self.peek() {
                Tok::Op('*') => Op::Mul,
                Tok::Op('/') => Op::Div,
                _ => break,
            };
            self.next();
            let rhs = self.unary()?;
            lhs = Ast::Bin(op, Box::new(lhs), Box::new(rhs));
        }
        Ok(lhs)
    }

    /// A sign binds looser than `^`: `-2^2` is −4, as it is on paper.
    fn unary(&mut self) -> Result<Ast, String> {
        self.enter()?;
        let r = match self.peek() {
            Tok::Op('-') => {
                self.next();
                Ast::Neg(Box::new(self.unary()?))
            }
            Tok::Op('+') => {
                self.next();
                self.unary()?
            }
            _ => self.power()?,
        };
        self.leave();
        Ok(r)
    }

    /// Right-associative, and the exponent may carry its own sign: `2^-1`.
    ///
    /// **A power after a literal of one unit is its unit's** (#905): `10mm^3` is ten cubic
    /// millimetres, `10 * (1mm)^3`, as SI writes `10 mm³` and as a reading prints one, and
    /// `(10mm)^3` is the cube of ten millimetres.  A power after feet and inches (`1' 6"^2`)
    /// would be no one unit's, so it is refused, saying to bracket the length.
    fn power(&mut self) -> Result<Ast, String> {
        let at = self.here();
        let literal = match self.peek() {
            Tok::Num(_, dim, of) => Some((*dim, *of)),
            _ => None,
        };
        let base = self.atom()?;
        if *self.peek() != Tok::Pow {
            return Ok(base);
        }
        self.next();
        let e = self.unary()?;
        match literal {
            Some((dim, Of::Unit(n, one))) => {
                let unit = Ast::Bin(Op::Pow, Box::new(Ast::Num(one, dim)), Box::new(e));
                Ok(Ast::Bin(Op::Mul, Box::new(Ast::Num(n, Dim::SCALAR)), Box::new(unit)))
            }
            Some((_, Of::FeetInches)) => Err(format!(
                "a power after feet and inches at {at} is no one unit's: bracket the length for \
                 its power (`(1' 6\")^2`), or write a number of one unit (`18in^2`)"
            )),
            _ => Ok(Ast::Bin(Op::Pow, Box::new(base), Box::new(e))),
        }
    }

    /// The signs before an axis or a line (#1897), `-std.x`, `-(-l)`: whether they turn it round, and
    /// how many brackets are open after them.
    fn signs(&mut self) -> (bool, usize) {
        let (mut turned, mut open) = (false, 0);
        while *self.peek() == Tok::Op('-') {
            self.next();
            turned = !turned;
            if *self.peek() == Tok::LParen {
                self.next();
                open += 1;
            }
        }
        (turned, open)
    }

    /// The `open` brackets of `signs`, closed.
    fn closed(&mut self, open: usize) -> Result<(), String> {
        for _ in 0..open {
            if *self.peek() != Tok::RParen {
                return Err(format!("expected `)` at {}", self.here()));
            }
            self.next();
        }
        Ok(())
    }

    /// The direction after `along:`, which ends a `distance` between two names, and whether it is the
    /// one written turned round (`along: -std.x`, #1897).
    fn direction(&mut self, name: &str, m: super::Measure, given: usize) -> Result<(String, bool), String> {
        if m != super::Measure::Distance || given != m.arity() {
            return Err(format!("`{ALONG}:` says which way a distance between two points is measured, \
                                `distance(a, b, {ALONG}: std.front.u)`, and `{name}` here takes none"));
        }
        let (turned, open) = self.signs();
        let Tok::Ident(d) = self.next() else {
            return Err(format!("`{ALONG}:` names a direction: an axis or a line"));
        };
        self.closed(open)?;
        match self.next() {
            Tok::RParen => Ok((d, turned)),
            _ => Err(format!("expected `)` at {}", self.here())),
        }
    }

    fn atom(&mut self) -> Result<Ast, String> {
        let at = self.here();
        match self.next() {
            Tok::Num(v, d, _) => Ok(Ast::Num(v, d)),
            Tok::Ident(name) => {
                // `not k == 3`, `not (k == 3)`: a condition as `k == 3` is (#1855)
                if name == "not" && !self.asking
                    && matches!(self.peek(), Tok::Ident(_) | Tok::Num(..) | Tok::LParen)
                {
                    return Err(NO_VALUE.to_string());
                }
                if *self.peek() != Tok::LParen {
                    return Ok(Ast::Var(name));
                }
                self.next();
                let of_faces: &[_] = if self.faces { OF_FACES } else { &[] };
                if let Some(&(_, m, n)) = MEASURES.iter().chain(of_faces).find(|f| f.0 == name) {
                    // a measurement's arguments are names of geometry, never numbers
                    let mut args = Vec::new();
                    loop {
                        match self.next() {
                            Tok::Ident(a) if a == ALONG && *self.peek() == Tok::Colon => {
                                self.next();
                                let (d, turned) = self.direction(&name, m, args.len())?;
                                // how far `b` is from `a` against `d` is how far `a` is from `b` along it
                                if turned { args.reverse(); }
                                args.push(d);
                                return Ok(Ast::Measure(m, args));
                            }
                            Tok::Ident(a) if args.len() < n => args.push(a),
                            Tok::Ident(_) => return Err(format!("`{name}` takes {n} argument(s)")),
                            _ => return Err(format!("`{name}` measures geometry: its arguments are names")),
                        }
                        match self.next() {
                            Tok::Comma => continue,
                            Tok::RParen => break,
                            _ => return Err(format!("expected `,` or `)` at {}", self.here())),
                        }
                    }
                    if args.len() != n {
                        return Err(format!("`{name}` takes {n} argument(s)"));
                    }
                    return Ok(Ast::Measure(m, args));
                }
                if name == "if" {
                    return self.choice();
                }
                if let Some(of) = name.strip_prefix(super::limits::OFF) {
                    return self.off(of);
                }
                if let Some(given) = name.strip_prefix(super::AS) {
                    return self.given(given);
                }
                if let Some((home, says)) = super::Home::read(&name, self.units) {
                    return self.homed(home, says);
                }
                let mut args = Vec::new();
                if *self.peek() != Tok::RParen {
                    loop {
                        args.push(self.expr()?);
                        match self.next() {
                            Tok::Comma => continue,
                            Tok::RParen => break,
                            _ => return Err(format!("expected `,` or `)` at {}", self.here())),
                        }
                    }
                } else {
                    self.next();
                }
                if name == super::limits::BENT && !args.is_empty() {
                    return Ok(Ast::Call(name, args));
                }
                let Some(&(_, lo, hi)) = FUNCTIONS.iter().find(|f| f.0 == name) else {
                    return Err(format!("unknown function `{name}`"));
                };
                if args.len() < lo || args.len() > hi {
                    let want = if lo == hi {
                        format!("{lo}")
                    } else if hi == usize::MAX {
                        format!("at least {lo}")
                    } else {
                        format!("{lo} to {hi}")
                    };
                    return Err(format!("`{name}` takes {want} argument(s)"));
                }
                Ok(Ast::Call(name, args))
            }
            Tok::LParen => {
                let e = self.expr()?;
                if self.next() != Tok::RParen {
                    return Err(format!("expected `)` at {at}"));
                }
                Ok(e)
            }
            Tok::End => Err("expected a value at the end".to_string()),
            _ => Err(format!("expected a value at {at}")),
        }
    }

    /// `#as.Length.flank.r(…)` past its `(` (#825, `Ast::As`): the number a function's formal is
    /// given, of the type it was declared.
    fn given(&mut self, given: &str) -> Result<Ast, String> {
        let (ty, called) = given.split_once('.').unwrap_or((given, ""));
        let (of, formal) = called.rsplit_once('.').unwrap_or(("", called));
        let dim = given_dim(ty);
        let a = self.expr()?;
        match self.next() {
            Tok::RParen => Ok(Ast::As(dim, format!("{formal}` of `{of}"), Box::new(a))),
            _ => Err(format!("expected `)` at {}", self.here())),
        }
    }

    /// `#unit.mm.120(…)` past its `(` (`Ast::Of`): what is said in a file in `mm`.
    fn homed(&mut self, home: super::Home, says: bool) -> Result<Ast, String> {
        let whole = self.pos == 2;
        let a = if whole { self.limited()? } else { self.expr()? };
        match self.next() {
            Tok::RParen => Ok(Ast::Of(home, says, Box::new(a))),
            _ => Err(format!("expected `)` at {}", self.here())),
        }
    }

    /// `if(c, a, b)` past its `(`: a condition, then the number where it holds and the number
    /// where it does not.  A comparison of names for what they stand for (`in`, `meets`) is a
    /// `when`'s, since what a name is is the elaborator's to say and no number's.
    fn choice(&mut self) -> Result<Ast, String> {
        let at = self.here();
        let asking = std::mem::replace(&mut self.asking, true);
        let c = self.cond()?;
        self.asking = asking;
        if c.names_geometry() {
            return Err(format!(
                "`if` chooses by comparing numbers, at {at}: what a name stands for (`in`, \
                 `meets`) is a set of faces' condition"
            ));
        }
        let expect = |p: &mut Parser<'_>, t: Tok| {
            if *p.peek() != t {
                return Err(format!(
                    "`if` takes a condition and two numbers: `if(c, a, b)`, at {}",
                    p.here()
                ));
            }
            p.next();
            Ok(())
        };
        expect(self, Tok::Comma)?;
        let a = self.expr()?;
        expect(self, Tok::Comma)?;
        let b = self.expr()?;
        expect(self, Tok::RParen)?;
        Ok(Ast::If(Box::new(c), Box::new(a), Box::new(b)))
    }
}

/// Parse an expression.  A syntax error, an unknown function or a wrong arity is an `Err`; a
/// name is not — what it stands for is the document's business, not the text's.
/// Parse in **millimetres**, a document that names no unit.  Every caller that has a document
/// uses `parse_in`.
pub fn parse(text: &str) -> Result<Parsed, String> {
    parse_in(text, Units::default())
}

pub fn parse_in(text: &str, units: Units) -> Result<Parsed, String> {
    whole(text, units, false, |p| p.limited()).map(|body| Parsed { body })
}

/// `parse_in` with a name alone, where `named` answers for it, let stand for a condition
/// (`if(hit, a, b)`): what a reader asks of a text that does not parse, since `hit` may be a
/// definition that did not work out and was said where it is (#1855).  The body is for what it
/// reads (`Ast::deps`) and never worked out.
pub fn parse_named_in(text: &str, units: Units, named: &dyn Fn(&str) -> bool)
    -> Result<Parsed, String> {
    read(text, units, false, named, |p| p.limited()).map(|body| Parsed { body })
}

/// `parse_named_in` of a condition, a set of faces' (`parse_face_condition_in`) where `faces`.
pub fn condition_named_in(text: &str, units: Units, faces: bool, named: &dyn Fn(&str) -> bool)
    -> Result<Cond, String> {
    read(text, units, faces, named, |p| p.condition())
}

/// The whole of a text read by one rule of the grammar, nothing left over.
fn whole<T>(
    text: &str,
    units: Units,
    faces: bool,
    rule: fn(&mut Parser<'_>) -> Result<T, String>,
) -> Result<T, String> {
    read(text, units, faces, &|_| false, rule)
}

/// `whole`, a name alone that `named` answers for let stand for a condition.
fn read<T>(
    text: &str,
    units: Units,
    faces: bool,
    named: &dyn Fn(&str) -> bool,
    rule: fn(&mut Parser<'_>) -> Result<T, String>,
) -> Result<T, String> {
    let marked = text.contains(super::AS) || super::homed(text) || super::has_limits(text);
    let most = if marked { super::MAX_WRITTEN } else { MAX_TEXT };
    if text.len() > most {
        return Err(format!("expression longer than {most} characters"));
    }
    let mut p = Parser {
        toks: tokenize(text, units, faces)?, pos: 0, depth: 0, faces, units, asking: false,
        limited: 0, named,
        text: if faces { text.chars().collect() } else { Vec::new() },
    };
    let body = rule(&mut p)?;
    if *p.peek() != Tok::End {
        return Err(format!("unexpected `{}` at {}", tok_text(p.peek()), p.here()));
    }
    Ok(body)
}

/// Parse a condition (#210): comparisons of numbers joined by `and`, `or` and `not`, in the
/// document's units.  A number alone is no condition: `when n { … }` is refused, since what a
/// number's truth would be is a convention the language does not keep.
pub fn parse_condition_in(text: &str, units: Units) -> Result<Cond, String> {
    whole(text, units, false, |p| p.condition())
}

/// `parse_condition_in` of a set of faces' condition, which may measure a face by its area too
/// (`OF_FACES`, #993), and ask of every face of another (`Cond::Every`).
pub fn parse_face_condition_in(text: &str, units: Units) -> Result<Cond, String> {
    whole(text, units, true, |p| p.condition())
}

fn tok_text(t: &Tok) -> String {
    match t {
        Tok::Num(v, _, _) => format!("{v}"),
        Tok::Ident(s) => s.clone(),
        Tok::Op(c) => c.to_string(),
        Tok::Within => "+/-".to_string(),
        Tok::Pow => "^".to_string(),
        Tok::LParen => "(".to_string(),
        Tok::RParen => ")".to_string(),
        Tok::Comma => ",".to_string(),
        Tok::Colon => ":".to_string(),
        Tok::Cmp(c) => c.text().to_string(),
        Tok::End => "end".to_string(),
    }
}

/// A bare number in digits — `5`, `-2.5`, `1e3` — is a constant, not an expression.  `None` for
/// anything else (names, operators, or a non-finite literal such as `inf`).
///
/// A mixed fraction is deliberately *not* one.  `3 1/8` is a number, but it is a number written
/// a particular way, and collapsing it to 3.125 throws away the way — see `notation`.
pub fn literal(text: &str) -> Option<f64> {
    text.trim().parse::<f64>().ok().filter(|v| v.is_finite())
}

/// A number written as one — `3`, `0mm`, `3 1/8`, `30deg` — and not a name or an expression,
/// which is the author's arithmetic.
pub fn is_literal(text: &str) -> bool {
    literal(text).is_some() || notation(text)
}

/// Recognize literal notation such as `3 1/8`, as distinct from an expression.
/// Edits may replace literal notation, but must preserve computed expressions.
pub fn notation(text: &str) -> bool {
    let t = text.trim();
    if t.parse::<f64>().is_ok() {
        return false;
    }
    let mm = Units::with_length("mm").expect("mm is a unit");
    let Ok(toks) = tokenize(t, mm, false) else { return false };
    // a sign in front changes nothing about whether the text is one number
    let v = match toks.as_slice() {
        [(Tok::Num(v, ..), _), (Tok::End, _)]
        | [(Tok::Op('-' | '+'), _), (Tok::Num(v, ..), _), (Tok::End, _)] => *v,
        _ => return false,
    };
    v.is_finite()
}

/// One number as it is written: what it is worth in the document's units, and the unit it is
/// written in — its suffix, and what one of that is worth.  `1' 6"` is written in inches, the
/// smaller of its two; `3 1/8` in none.
pub struct Literal<'a> {
    pub value: f64,
    pub unit: Option<(&'a str, f64)>,
}

/// A text that is one number (`is_literal`), read in `units`; `None` for anything else.
pub fn literal_in(text: &str, units: Units) -> Option<Literal<'_>> {
    let t = text.trim();
    if let Some(value) = literal(t) {
        return Some(Literal { value, unit: None });
    }
    let toks = tokenize(t, units, false).ok()?;
    let (value, dim) = match toks.as_slice() {
        [(Tok::Num(v, d, _), _), (Tok::End, _)]
        | [(Tok::Op('+'), _), (Tok::Num(v, d, _), _), (Tok::End, _)] => (*v, *d),
        [(Tok::Op('-'), _), (Tok::Num(v, d, _), _), (Tok::End, _)] => (-*v, *d),
        _ => return None,
    };
    if !value.is_finite() {
        return None;
    }
    let unit = if dim.is_scalar() {
        None
    } else {
        // the suffix after the last digit: `"` of `1' 6 3/16"`
        let end = t.rfind(|c: char| c.is_ascii_digit() || c == '.')? + 1;
        let word = t[end..].trim();
        let u = unit(match word { "'" => "ft", "\"" => "in", w => w })?;
        Some((word, units.convert(1.0, u)))
    };
    Some(Literal { value, unit })
}

/// Whether a text that is one number (`notation`) wrote its unit — `45deg`, `3mm`, `1' 6"` —
/// as against a bare `3 1/8`, which takes the unit of the slot it stands in.  What a printer
/// asks before putting a degree sign after it.
pub fn names_unit(text: &str) -> bool {
    let mm = Units::with_length("mm").expect("mm is a unit");
    let Ok(toks) = tokenize(text.trim(), mm, false) else { return false };
    match toks.as_slice() {
        [(Tok::Num(_, d, _), _), (Tok::End, _)]
        | [(Tok::Op('-' | '+'), _), (Tok::Num(_, d, _), _), (Tok::End, _)] => !d.is_scalar(),
        _ => false,
    }
}
