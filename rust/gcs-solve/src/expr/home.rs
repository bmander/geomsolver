//! **Whose a plain number is** (#61, [0.383]): a part's file is read in its own unit, so a number
//! with no unit on it is known by the file it was written in until something takes it for a
//! length.
//!
//! Each expression of a drawing whose files name more than one unit is written `#unit.mm.120(…)`
//! before anything is read (`gcs_core::own_units`): what it holds was said in a file in `mm`, and
//! the statement saying it is at 120 of the program's text.  No source can spell it, and a drawing
//! of one unit has none.  The outermost says where the expression **stands**, which is the file a
//! number that says no unit is a length of; the ones within, that a name's value was written in
//! another.  A plain number of one file taken for a length in a file of another unit is refused:
//! nothing says which of the two it was meant in (`Aff::taken`).

use crate::fmath::Det;
use super::{eval::dimension, names_in, parse_in, Aff, Ast};
use crate::units::{Dim, Units};

/// How a text writes `Ast::Of`: this, the unit, then where it is said; `#seat` where nothing in it
/// was said there, and it only stands there.
pub const UNIT: &str = "#unit.";
pub const SEAT: &str = "#seat.";
/// A number a word's use gave it: as `UNIT`, of the use's file wherever the word's body is.
const GIVEN: &str = "#given.";

/// A file's unit, and where in the program's text the number was said in it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Home {
    pub unit: &'static str,
    /// What one of it is worth in the drawing's own.
    pub per: f64,
    pub at: u32,
    /// Whether a use of a word gave it (`Aff::given`).
    given: bool,
}

impl Home {
    /// The file of the unit named `unit`, in a drawing in `units`.
    pub fn named(unit: &str, units: Units) -> Option<Home> {
        let &(unit, u) = crate::units::UNITS.iter().find(|(n, _)| *n == unit)?;
        Some(Home { unit, per: units.convert(1.0, u), at: 0, given: false })
    }

    /// Whose a plain number said here is.
    pub fn whose(&self) -> Homes { Homes { seat: Some(*self), of: vec![*self] } }

    /// The same file, a number of it said at `at`.
    pub fn said_at(&self, at: u32) -> Home { Home { at, ..*self } }

    /// `#unit.mm.120`, as a call names it, and whether what it holds was said there; `None` for a
    /// name that marks nothing.
    pub(super) fn read(name: &str, units: Units) -> Option<(Home, bool)> {
        let (mark, said) = [UNIT, SEAT, GIVEN].into_iter()
            .find_map(|m| Some((m, name.strip_prefix(m)?)))?;
        let (unit, at) = said.split_once('.')?;
        let at = at.parse().ok()?;
        Some((Home { at, given: mark == GIVEN, ..Home::named(unit, units)? }, mark != SEAT))
    }

    /// `text`, said in this file.
    pub fn wrap(&self, text: &str) -> String {
        wrapped(if self.given { GIVEN } else { UNIT }, self.unit, self.at, text)
    }

    /// `text`, standing in this file and said in another.
    pub fn seat(&self, text: &str) -> String { wrapped(SEAT, self.unit, self.at, text) }
}

fn wrapped(mark: &str, unit: &str, at: u32, text: &str) -> String {
    format!("{mark}{unit}.{at}({text})")
}

impl crate::archive::Wire for Home {
    fn put(&self, out: &mut Vec<u8>) -> Option<()> {
        self.unit.to_string().put(out)?;
        self.per.put(out)?;
        self.at.put(out)?;
        self.given.put(out)
    }
    fn get(r: &mut crate::archive::Reader<'_>) -> Option<Self> {
        let name = r.read::<String>()?;
        let unit = crate::units::UNITS.iter().find(|(n, _)| *n == name)?.0;
        Some(Home { unit, per: r.read()?, at: r.read()?, given: r.read()? })
    }
    crate::whole!();
}

/// The files a plain number came from, one of each unit, and the one it stands in.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Homes {
    seat: Option<Home>,
    of: Vec<Home>,
}
crate::record!(Homes { seat, of });

impl Homes {
    /// The units of the files it came from.
    pub fn units(&self) -> impl Iterator<Item = &'static str> + '_ {
        self.of.iter().map(|h| h.unit)
    }

    fn add(&mut self, h: Home) {
        if !self.of.iter().any(|o| o.unit == h.unit) {
            self.of.push(h);
        }
    }

    fn join(&mut self, o: &Homes) { o.of.iter().for_each(|h| self.add(*h)); }

    /// What one of the plain number is worth as a length where it stands, and the unit it is one
    /// of; or why it is refused there: it holds one from a file of another unit.  One a word was
    /// given is of the use's file, and refused only beside one of the word's own.
    fn worth(&self) -> Result<Option<Home>, String> {
        let Some(seat) = self.seat.or(self.of.first().copied()) else { return Ok(None) };
        if let [given @ Home { given: true, .. }] = self.of[..] { return Ok(Some(given)); }
        match self.of.iter().find(|h| h.unit != seat.unit) {
            Some(h) => Err(foreign(h, &seat)),
            None => Ok(Some(seat)),
        }
    }
}

/// The refusal, over the two places: `gcs_core::own_units` says the names and the files.
fn foreign(h: &Home, seat: &Home) -> String {
    format!("{} is a plain number of a file in `{}`, and is taken for a length in a file in `{}`: \
             write its unit where it is said", wrapped(UNIT, h.unit, h.at, ""), h.unit, seat.unit)
}

/// Whose a plain number is: nothing said where the drawing's files are of one unit.
pub type Whose = Option<Box<Homes>>;

/// Two operands' files, where what they come to is a plain number still.
pub(super) fn joined(a: &Whose, b: &Whose, dim: Dim) -> Whose {
    if !dim.is_scalar() { return None; }
    match (a, b) {
        (None, None) => None,
        (Some(x), None) | (None, Some(x)) => Some(x.clone()),
        (Some(x), Some(y)) => {
            let mut x = x.clone();
            x.join(y);
            Some(x)
        }
    }
}

impl Aff {
    /// The number `v` of dimension `dim`, a plain one `whose` it is.
    pub fn kept(v: f64, dim: Dim, whose: Whose) -> Aff {
        Aff { home: whose, ..Aff::of_dim(v, dim) }
    }

    /// Whose this plain number is, to be kept beside it (`Aff::kept`).
    pub fn whose(&self) -> Whose { self.home.clone() }

    /// `body`, worked out to this, read in the file `h`.
    pub(super) fn stands(mut self, h: &Home, says: bool, body: &Ast) -> Aff {
        if self.dim.is_scalar() {
            let homes = self.home.get_or_insert_default();
            if says && body.says_plain() {
                homes.add(*h);
            }
            homes.seat = Some(*h);
        }
        self
    }

    /// As a word is given it, where its use is: a plain number said there is one of that file's
    /// wherever the word's body is.
    pub fn given(mut self) -> Aff {
        if let Some(h) = &mut self.home {
            if h.seat.is_none_or(|s| h.of.iter().all(|o| o.unit == s.unit)) {
                h.of.iter_mut().for_each(|o| o.given = true);
            }
        }
        self
    }

    /// As a name reads it: from where it was said, standing nowhere yet.
    pub(super) fn named(mut self) -> Aff {
        if let Some(h) = &mut self.home {
            h.seat = None;
            if h.of.is_empty() { self.home = None; }
        }
        self
    }

    /// **This number taken by a slot of dimension `want`**, which a message calls `what`: refused
    /// where it says it is another (`Dim::require`); and a plain number, which a slot makes one of
    /// its dimension, is where that has a length in it one in the unit of the file it stands in
    /// (`Homes::worth`).
    pub fn taken(self, want: Dim, what: &str) -> Result<Aff, String> {
        self.dim.require(want, what)?;
        let by = self.worth(want)?;
        if want.is_scalar() {
            // a `Scalar` is a number and no file's
            return Ok(Aff { home: None, ..self });
        }
        Ok(match by == 1.0 {
            true => self,
            false => self.times(by),
        }.as_dim(want))
    }

    /// What one of this plain number is worth in a slot of dimension `want`, in the drawing's
    /// unit.
    pub(super) fn worth(&self, want: Dim) -> Result<f64, String> {
        if want.len.is_zero() || !self.dim.is_scalar() { return Ok(1.0); }
        let home = match &self.home {
            Some(h) => h.worth()?,
            None => None,
        };
        Ok(home.map_or(1.0, |h| h.per.dpowf(want.len.value())))
    }

    /// `text`, which writes this number, saying the files it came from and where it stands.
    pub fn said(&self, text: String) -> String {
        let Some(h) = self.home.as_ref().filter(|_| self.dim.is_scalar()) else { return text };
        let text = h.of.iter().enumerate().fold(text, |t, (k, h)| match k {
            0 => h.wrap(&t),
            _ => format!("{t} + {}", h.wrap("0")),
        });
        match h.seat {
            Some(s) if h.of.len() != 1 || h.of[0].unit != s.unit => s.seat(&text),
            _ => text,
        }
    }

    /// The number `v` as this is one, written so that reading it back gives what this is
    /// (`Dim::number_text`).
    pub fn text(&self, v: f64, units: Units) -> String {
        self.said(self.dim.number_text(v, units))
    }
}

impl Ast {
    /// Whether a number with no unit is written in it, by the file it is said in.
    fn says_plain(&self) -> bool {
        match self {
            Ast::Num(_, d) => d.is_scalar(),
            Ast::Neg(a) => a.says_plain(),
            Ast::Bin(_, a, b) | Ast::If(_, a, b) => a.says_plain() || b.says_plain(),
            Ast::Call(_, args) => args.iter().any(Ast::says_plain),
            // what a function was given is what its formal is
            Ast::As(..) | Ast::Of(..) | Ast::Var(_) | Ast::Measure(..) | Ast::Off(_) => false,
            Ast::Within(a, ..) => a.says_plain(),
        }
    }

    /// This, a plain number, as one of dimension `want`: times what one of it is worth where it
    /// stands (`Aff::taken`), `of` saying what each name it reads is.
    pub fn brought(self, want: Dim, of: &dyn Fn(&str) -> Option<Dim>) -> Result<Ast, String> {
        if want.len.is_zero() { return Ok(self); }
        let by = self.homes(of).worth()?.map_or(1.0, |h| h.per.dpowf(want.len.value()));
        Ok(match by == 1.0 {
            true => self,
            false => Ast::Bin(super::Op::Mul, Box::new(self),
                              Box::new(Ast::Num(by, Dim::SCALAR))),
        })
    }

    /// The files the plain number this comes to is from, its names' own not known.
    fn homes(&self, of: &dyn Fn(&str) -> Option<Dim>) -> Homes {
        let mut out = Homes::default();
        if dimension(self, of).is_ok_and(|d| d.is_some_and(|d| !d.is_scalar())) {
            return out;
        }
        match self {
            Ast::Of(h, says, a) => {
                out = a.homes(of);
                if *says && a.says_plain() { out.add(*h); }
                out.seat = Some(*h);
            }
            Ast::Neg(a) => out = a.homes(of),
            Ast::Bin(_, a, b) | Ast::If(_, a, b) => {
                out.join(&a.homes(of));
                out.join(&b.homes(of));
            }
            Ast::Call(_, args) => args.iter().for_each(|a| out.join(&a.homes(of))),
            // a number with limits is a length
            Ast::As(..) | Ast::Num(..) | Ast::Var(_) | Ast::Measure(..) | Ast::Within(..)
            | Ast::Off(_) => {}
        }
        out
    }
}

/// Whether a text says whose its numbers are.
pub fn homed(text: &str) -> bool { [UNIT, SEAT, GIVEN].iter().any(|m| text.contains(m)) }

/// `text` saying no longer whose its numbers are: as its source writes it, but for a value's
/// brackets.  A place a refusal names (`foreign`) is kept.
pub fn unhomed(text: &str) -> String {
    if !homed(text) { return text.to_string(); }
    let mut out = String::with_capacity(text.len());
    // the brackets the marks opened, by how deep each stands
    let (mut depth, mut marks, mut at) = (0usize, Vec::new(), 0);
    let mut cuts = names_in(text).into_iter()
        .filter(|n| homed(&text[n.lo..n.hi]) && !text[n.hi..].starts_with("()")).peekable();
    while let Some(c) = text[at..].chars().next() {
        if let Some(n) = cuts.next_if(|n| n.lo == at) {
            match n.call {
                Some(open) => {
                    depth += 1;
                    marks.push(depth);
                    at = open + 1;
                }
                None => at = n.hi,
            }
            continue;
        }
        at += c.len_utf8();
        match c {
            '(' => depth += 1,
            ')' if marks.last() == Some(&depth) => {
                marks.pop();
                depth -= 1;
                continue;
            }
            ')' => depth = depth.saturating_sub(1),
            _ => {}
        }
        out.push(c);
    }
    out
}

/// `text` as it is written, no space about it: what a name or a word standing alone is known by.
pub fn bare(text: &str) -> String { unhomed(text).trim().to_string() }

/// `text` with what each function in it is given said whole, as its formal's type takes it
/// (`Ast::As`).
fn typed(text: &str, units: Units, of: &dyn Fn(&str) -> Option<Dim>) -> Result<String, String> {
    let mut out = String::with_capacity(text.len());
    let mut at = 0;
    for n in names_in(text) {
        let Some(ty) = text[n.lo..n.hi].strip_prefix(super::AS).filter(|_| n.lo >= at) else {
            continue;
        };
        let Some(open) = n.call else { continue };
        let Some((close, _)) = super::call_ends(text, open) else { continue };
        let want = super::parser::given_dim(ty.split('.').next().unwrap_or(ty));
        out.push_str(&text[at..=open]);
        out.push_str(&explicit(&text[open + 1..close], want, units, of)?);
        at = close;
    }
    out.push_str(&text[at..]);
    Ok(out)
}

/// **A text taken by a slot of dimension `want`, said whole**: a plain number a length in the unit
/// of the file it stands in, `(2 * r) * 1mm`, and the marks taken off — what is kept past the
/// elaborator, where nothing knows a file.  `of` says what each name it reads is.  Refused as
/// `Aff::taken` refuses it; a text that does not read is left for its reader to refuse.
pub fn explicit(text: &str, want: Dim, units: Units, of: &dyn Fn(&str) -> Option<Dim>)
    -> Result<String, String>
{
    if !homed(text) { return Ok(text.to_string()); }
    let text = &typed(text, units, of)?;
    let plain = unhomed(text);
    let Ok(p) = parse_in(text, units) else { return Ok(plain) };
    if want.len.is_zero() || !matches!(dimension(&p.body, of), Ok(Some(d)) if d.is_scalar()) {
        return Ok(plain);
    }
    let Some(h) = p.body.homes(of).worth()?.filter(|h| h.per != 1.0) else { return Ok(plain) };
    Ok(match want.len.whole() {
        Some(1) if super::literal(&plain).is_some() => format!("{}{}", plain.trim(), h.unit),
        Some(1) => format!("({plain}) * 1{}", h.unit),
        _ => format!("({plain}) * {}", h.per.dpowf(want.len.value())),
    })
}
