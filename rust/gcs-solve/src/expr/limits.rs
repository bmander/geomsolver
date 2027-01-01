//! **A number with limits** (#1898): `20mm +/- 0.1mm` is 20 mm where the drawing is solved and
//! shown, and any size from 19.9 mm to 20.1 mm where a claim is judged.
//!
//! What is worked out from such a number keeps how it varies beside what it is as stated
//! (`Aff::off`): a sum of each number with limits it reads, times a factor.  What is stated is worked
//! out as if there were no limits, to the last bit.  Every reader that asks for a plain number
//! (`Aff::number`) is refused one that varies, and one that means the size as stated says so
//! (`Aff::stated`).
//!
//! A number with limits is written `#off.plate.bore(0mm, 0.021mm, 25mm)` once it is known whose
//! it is: how far it is from what is stated, the least and the most, and what is stated.  No source
//! can spell it.

use super::{Aff, Ast, Cmp, Cond, Env, ExprError, Measurer};
use crate::units::{Dim, Units};
use std::collections::{BTreeMap, BTreeSet};

/// How a text writes how far a number with limits is from what it is stated as: this, then the
/// number's name.
pub const OFF: &str = "#off.";
/// How a text writes what is worked out from numbers with limits other than by a sum: what it comes
/// to as stated, then each of them.
pub(super) const BENT: &str = "#bent";
/// How `A +/- B` is written, for a message.
pub const SPELLED: &str = "+/-";

/// The limits written on a number: the name it is known by, what it is stated as, and the least and
/// the most its size differs from that.  What is stated need not lie between them.
#[derive(Clone, Debug, PartialEq)]
pub struct Limits {
    pub name: String,
    pub stated: f64,
    pub lo: f64,
    pub hi: f64,
}

impl Limits {
    /// The name of the number with limits standing at `at` of the program's text, in what `prefix`
    /// is the prefix of, where nothing names it: a place, which no name begins as.
    pub fn unnamed(prefix: &str, at: u32) -> String {
        format!("{prefix}{at}")
    }

    /// The number's own name; `None` where it was written in place.
    pub fn called(&self) -> Option<&str> {
        let last = self.name.rsplit('.').next().unwrap_or("");
        (!last.starts_with(|c: char| c.is_ascii_digit())).then_some(self.name.as_str())
    }

    /// `20mm +/- 0.1mm`, `25mm +/- (0mm, 0.021mm)`.
    pub fn text(&self, units: Units) -> String {
        let say = |v: f64| said(v, units);
        match self.lo == -self.hi {
            true => format!("{} {SPELLED} {}", say(self.stated), say(self.hi)),
            false => format!("{} {SPELLED} ({}, {})", say(self.stated), say(self.lo), say(self.hi)),
        }
    }

    /// The number at `off` from what is stated: `bore = 25.021mm`, or, of one written in place,
    /// `20mm +/- 0.1mm = 19.9mm`.
    pub fn at(&self, off: f64, units: Units) -> String {
        let name = self.called().map_or_else(|| self.text(units), str::to_string);
        format!("{name} = {}", said(self.stated + off, units))
    }
}

/// A length as a person reads it: what rounding leaves at the end taken off.
pub fn said(v: f64, units: Units) -> String {
    Dim::LENGTH.number_text(format!("{v:.9e}").parse().unwrap_or(v) + 0.0, units)
}

/// How a number varies with the numbers with limits it is worked out from.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Varies {
    /// Each it reads, in the order of their names, and what one of it is worth here.
    of: Vec<(Limits, f64)>,
    /// How far the sum of them may be from the truth.
    err: f64,
    /// Why no sum of them says how it varies, where none does.
    why: Option<String>,
}

/// `None` where the number is one number: all but every number with none.
pub type Off = Option<Box<Varies>>;

impl Varies {
    /// Each number with limits it reads, and what one of it is worth here.
    pub fn of(&self) -> &[(Limits, f64)] { &self.of }

    /// Why nothing says how it varies.
    pub fn why(&self) -> Option<&str> { self.why.as_deref() }

    fn kept(self) -> Off {
        (!self.of.is_empty() || self.why.is_some() || self.err > 0.0).then(|| Box::new(self))
    }

    fn times(&self, k: f64) -> Off {
        let of = self.of.iter().map(|(l, m)| (l.clone(), m * k)).filter(|(_, m)| *m != 0.0);
        Varies { of: of.collect(), err: self.err * k.abs(), why: self.why.clone() }.kept()
    }

    /// The least and the most it adds.
    fn span(&self) -> (f64, f64) {
        self.of.iter().fold((-self.err, self.err), |(lo, hi), (l, m)| {
            let (a, b) = (m * l.lo, m * l.hi);
            (lo + a.min(b), hi + a.max(b))
        })
    }

    /// The names read, for a message.
    pub fn names(&self, units: Units) -> String {
        let said: Vec<String> = self.of.iter().take(3).map(|(l, _)| match l.called() {
            Some(n) => format!("`{n}`"),
            None => format!("`{}`", l.text(units)),
        }).collect();
        said.join(", ")
    }
}

/// `a + k * b`.
pub(super) fn plus(a: &Off, b: &Off, k: f64) -> Off {
    let (a, b) = match (a, b) {
        (None, None) => return None,
        (Some(a), None) => return Some(a.clone()),
        (None, Some(b)) => return b.times(k),
        (Some(a), Some(b)) => (a, b),
    };
    let mut of: BTreeMap<&str, (&Limits, f64)> =
        a.of.iter().map(|(l, m)| (l.name.as_str(), (l, *m))).collect();
    for (l, m) in &b.of {
        of.entry(&l.name).or_insert((l, 0.0)).1 += k * m;
    }
    let of = of.into_values().filter(|(_, m)| *m != 0.0).map(|(l, m)| (l.clone(), m)).collect();
    Varies { of, err: a.err + b.err * k.abs(), why: a.why.clone().or_else(|| b.why.clone()) }
        .kept()
}

/// `a` times `k`.
pub(super) fn times(a: &Off, k: f64) -> Off {
    a.as_ref().and_then(|a| a.times(k))
}

/// What is worked out from `parts` other than by a sum: it reads what they read, and nothing says
/// how it varies.
pub(super) fn bent<'a>(parts: impl IntoIterator<Item = &'a Off>) -> Off {
    let sum = parts.into_iter().flatten().fold(Varies::default(), |mut all, p| {
        for (l, _) in &p.of {
            if !all.of.iter().any(|(o, _)| o.name == l.name) { all.of.push((l.clone(), 1.0)); }
        }
        all.why = all.why.or_else(|| p.why.clone());
        all
    });
    if sum.of.is_empty() && sum.why.is_none() { return None; }
    let why = sum.why.clone().unwrap_or_else(|| format!(
        "{} is read other than in a sum, and only a sum of numbers with limits, each times a plain \
         number, is judged over them yet", sum.names(Units::default())));
    let mut of = sum.of;
    of.sort_by(|a, b| a.0.name.cmp(&b.0.name));
    Varies { of, err: 0.0, why: Some(why) }.kept()
}

impl Aff {
    /// This, varying as `off` says.
    pub fn varying(self, of: Vec<(Limits, f64)>, err: f64) -> Aff {
        let mut of: Vec<_> = of.into_iter().filter(|(_, m)| *m != 0.0).collect();
        of.sort_by(|a, b| a.0.name.cmp(&b.0.name));
        Aff { off: Varies { of, err, why: None }.kept(), ..self }
    }

    /// This, `why` being why nothing says how it varies.
    pub fn unsaid(self, why: impl Into<String>) -> Aff {
        Aff { off: Varies { why: Some(why.into()), ..Varies::default() }.kept(), ..self }
    }

    /// How it varies; `None` where it is one number.
    pub fn varies(&self) -> Option<&Varies> { self.off.as_deref() }

    /// The number as stated, whatever its limits, where it is no unknown's.
    pub fn stated(&self) -> Option<f64> { self.free.is_none().then_some(self.c) }

    /// Itself as stated: the limits, which its reader does not judge by, left off.
    pub fn as_stated(self) -> Aff { Aff { off: None, ..self } }

    /// Its value where each number with limits is `at` from what is stated.
    fn sized(&self, at: &Sizes) -> f64 {
        self.varies().map_or(self.c, |v| v.of.iter().fold(self.c, |c, (l, m)| {
            c + m * at.get(&l.name).map_or(0.0, |s| s.1)
        }))
    }

    /// The number with limits written in it with no name yet known by `name`.
    pub fn minted(mut self, name: &str) -> Aff {
        if let Some(v) = &mut self.off {
            v.of.iter_mut().filter(|(l, _)| l.name.is_empty())
                .for_each(|(l, _)| l.name = name.to_string());
            v.of.sort_by(|a, b| a.0.name.cmp(&b.0.name));
        }
        self
    }

    /// Whether a number with limits is written in it that nothing has named (`minted`).
    pub fn unminted(&self) -> bool {
        self.varies().is_some_and(|v| v.of.iter().any(|(l, _)| l.name.is_empty()))
    }

    /// What its text adds for how it varies: ` + 2 * #off.bore(0mm, 0.021mm, 25mm)`.
    pub fn off_text(&self, units: Units) -> String {
        let Some(v) = self.varies() else { return String::new() };
        let say = |v: f64| Dim::LENGTH.number_text(v, units);
        // what one of it is worth, of the dimension the whole and a length differ by
        let by = self.dim.div(Dim::LENGTH);
        let one = |l: &Limits| format!("{OFF}{}({}, {}, {})", l.name, say(l.lo), say(l.hi),
                                       say(l.stated));
        if v.why.is_some() {
            let of: Vec<String> = v.of.iter().map(|(l, _)| one(l)).collect();
            return format!(" + {BENT}({}, {})", self.dim.number_text(0.0, units), of.join(", "));
        }
        v.of.iter().map(|(l, m)| match *m == 1.0 && by.is_scalar() {
            true => format!(" + {}", one(l)),
            false => format!(" + {} * {}", by.number_text(*m, units), one(l)),
        }).collect()
    }

    /// Itself as a text: what it is as stated, and how it varies.
    pub fn whole_text(&self, units: Units) -> String {
        format!("{}{}", self.text(self.c, units), self.off_text(units))
    }
}

/// `nominal +/- (lo, hi)`: the number stated, and what its limits come to, refused by name where
/// they are none.
pub(super) fn within(x: Aff, lo: Option<Aff>, hi: Aff) -> Result<Aff, ExprError> {
    let dim = |d: Dim| ExprError::dimension(format!(
        "`{SPELLED}` gives a length its limits, and this is {}: write its unit, \
         `20mm {SPELLED} 0.1mm`", d.name()));
    let whole = lo.iter().chain([&hi]).try_fold(x.dim, |d, a| d.agree(a.dim).ok_or_else(|| {
        ExprError::dimension(format!(
            "the limits of {} are {}: `{SPELLED}` needs one dimension, not two", d.name(),
            a.dim.name()))
    }))?;
    if whole != Dim::LENGTH {
        return Err(dim(whole));
    }
    let number = |a: &Aff| a.number().filter(|v| v.is_finite()).ok_or_else(|| ExprError::from(
        format!("a limit after `{SPELLED}` is a plain number, with no limits and no unknown in it")));
    let (hi, even) = (number(&hi)?, lo.is_none());
    let lo = lo.as_ref().map_or(Ok(-hi), number)?;
    if lo >= hi {
        return Err(ExprError::from(match (even, lo == hi) {
            (true, true) => format!("`{SPELLED}` 0 leaves one size: leave the limits off"),
            (true, false) => format!("`{SPELLED}` takes how far either way, a number above 0"),
            (false, _) => format!("the limits of a number are the lower and then the upper, \
                                   `25mm {SPELLED} (0mm, 0.021mm)`, and here the first is not \
                                   below the second"),
        }));
    }
    if let Some(n) = &x.free {
        return Err(ExprError::from(format!("`{SPELLED}` gives a number stated its limits, and this \
            reads `{n}`, an unknown of the drawing")));
    }
    let x = Aff { dim: whole, home: None, ..x };
    let own = Limits { name: String::new(), stated: x.c, lo, hi };
    let off = plus(&x.off, &Varies { of: vec![(own, 1.0)], ..Varies::default() }.kept(), 1.0);
    Ok(Aff { off, ..x })
}

/// What limits written within a number, a call or a condition are told.
pub const NOT_WHOLE: &str = "`+/-` gives a whole dimension or a named value its limits, and nothing \
    within a sum, a call or a condition: give the number a name, `w := 20mm +/- 0.1mm`, and read \
    that";

/// Whether the whole number `text` is given its limits where it is written.
pub fn written(text: &str, units: Units) -> bool {
    fn is(a: &Ast) -> bool {
        match a {
            Ast::Within(..) => true,
            Ast::Of(_, _, a) => is(a),
            _ => false,
        }
    }
    text.contains(SPELLED) && super::parse_in(text, units).is_ok_and(|p| is(&p.body))
}

/// Why `what`, one number, is not given by one with limits.
pub fn one_number(v: &Varies, what: &str) -> String {
    let (what, names) = (super::unhomed(what.trim()), v.names(Units::default()));
    let read = if names == format!("`{what}`") { String::new() } else { format!("`{what}` reads ") };
    format!("{read}{names}, which has limits, and one number is wanted here: give it one without \
             `+/-`")
}

/// The same, of the number itself.
pub fn one_number_of(l: &Limits) -> String {
    let name = l.called().map_or_else(|| l.text(Units::default()), str::to_string);
    format!("`{name}` has limits, and one number is wanted here: give it one without `+/-`")
}

/// Why a number with limits decides nothing: which side of a `when`, a count or an `if` is taken.
pub fn decides(v: &Varies) -> String {
    format!("{} has limits, and what decides a `when`, an `if` or a count is one number: the parts \
             within the limits would not all be one drawing", v.names(Units::default()))
}

// ---- judged over every size -----------------------------------------------------------------

/// The numbers with limits at one choice of sizes, by name, and how far each is from what is stated.
pub type Sizes = BTreeMap<String, (Limits, f64)>;

/// What is found of a claim over every size within the limits it reads.
#[derive(Clone, Debug, PartialEq)]
pub enum Verdict {
    /// Proved for every one; the sizes that bring it nearest to failing.
    Holds(Sizes),
    /// It fails at these.
    Fails(Sizes),
    /// Not decided, and why.
    Unsettled(String),
}

impl Verdict {
    pub fn holds(&self) -> bool { matches!(self, Verdict::Holds(_)) }
}

/// How near to one another two numbers are one, where `size` is what they are measured in: a
/// billionth, as `Cmp::keeps` has it.
const SLACK: f64 = 1e-9;

/// **Whether `c` holds for every size within the limits** of the numbers it reads (#1898): `None`
/// where it reads none, and with the verdict the names of those it reads.  Each comparison is of two
/// sums, so what brings it nearest to failing is each number at an end.  `size` is how large the
/// drawing measured is, which rounding is of.
pub fn judge_within(c: &Cond, env: &dyn Env, measure: Option<Measurer>, size: f64)
    -> Result<Option<(Verdict, BTreeSet<String>)>, ExprError>
{
    let cmp = |x: &Cond| compared(x, env, measure);
    let mut read = None;
    let v = weigh(c, false, &cmp, size, &mut read)?;
    // a side of an `or` that fails at one choice of sizes and the other at another: the whole is
    // asked at each
    let v = match v {
        Found::Both(_, Some(why)) => Verdict::Unsettled(why),
        Found::Both(at, None) => {
            let mut worst = None;
            for s in at {
                if !stands(c, false, &cmp, size, &s)? { worst = Some(s); break; }
            }
            let why = "each side of an `or` fails at some sizes, and none were found where both do";
            worst.map_or(Verdict::Unsettled(why.to_string()), Verdict::Fails)
        }
        Found::Said(v) => v,
    };
    Ok(read.map(|names| (v, names)))
}

/// One comparison's two sides; `None` for what compares no two numbers.
type Compared<'a> = &'a dyn Fn(&Cond) -> Result<(Cmp, Aff, Aff), ExprError>;

fn compared(c: &Cond, env: &dyn Env, measure: Option<Measurer>)
    -> Result<(Cmp, Aff, Aff), ExprError>
{
    let Cond::Cmp(op, a, b) = c else {
        return Err(ExprError::from("a claim over limits compares numbers".to_string()));
    };
    let (x, y) = super::eval::two(*op, a, b, env, measure)?;
    Ok((*op, x, y))
}

enum Found {
    Said(Verdict),
    /// Each side of an `or` fails at its own sizes, or why one is not decided.
    Both(Vec<Sizes>, Option<String>),
}

fn weigh(c: &Cond, not: bool, cmp: Compared, size: f64, read: &mut Option<BTreeSet<String>>)
    -> Result<Found, ExprError>
{
    use Found::Said;
    use Verdict::*;
    Ok(match c {
        Cond::Not(a) => weigh(a, !not, cmp, size, read)?,
        Cond::And(a, b) | Cond::Or(a, b) => {
            let (p, q) = (weigh(a, not, cmp, size, read)?, weigh(b, not, cmp, size, read)?);
            let and = matches!(c, Cond::And(..)) != not;
            match (and, p, q) {
                (true, Said(Fails(s)), _) | (true, _, Said(Fails(s))) => Said(Fails(s)),
                (true, Said(Holds(s)), Said(Holds(t))) => Said(Holds(joined(s, t))),
                (true, Said(Unsettled(w)), _) | (true, _, Said(Unsettled(w))) => {
                    Said(Unsettled(w))
                }
                (true, x @ Found::Both(..), _) | (true, _, x) => x,
                (false, Said(Holds(s)), _) | (false, _, Said(Holds(s))) => Said(Holds(s)),
                (false, p, q) => {
                    let (mut at, mut why) = (Vec::new(), None);
                    for side in [p, q] {
                        match side {
                            Said(Fails(s)) => at.push(s),
                            Said(Unsettled(w)) => why = why.or(Some(w)),
                            Found::Both(s, w) => { at.extend(s); why = why.or(w); }
                            Said(Holds(_)) => {}
                        }
                    }
                    Found::Both(at, why)
                }
            }
        }
        _ => {
            let (op, x, y) = cmp(c)?;
            for v in [&x.off, &y.off].into_iter().flatten() {
                read.get_or_insert_default().extend(v.of.iter().map(|(l, _)| l.name.clone()));
            }
            Said(least(if not { negated(op) } else { op }, &x, &y, size))
        }
    })
}

/// What `op` is where it does not hold.
fn negated(op: Cmp) -> Cmp {
    match op {
        Cmp::Lt => Cmp::Ge,
        Cmp::Le => Cmp::Gt,
        Cmp::Gt => Cmp::Le,
        Cmp::Ge => Cmp::Lt,
        Cmp::Eq => Cmp::Ne,
        Cmp::Ne => Cmp::Eq,
    }
}

/// Two choices of sizes a conjunction's sides are each nearest to failing at, where they are one.
fn joined(s: Sizes, t: Sizes) -> Sizes {
    if s == t || t.is_empty() { return s; }
    if s.is_empty() { t } else { Sizes::new() }
}

/// `x op y` at the sizes that bring it nearest to failing.
fn least(op: Cmp, x: &Aff, y: &Aff, size: f64) -> Verdict {
    let d = Varies::default();
    let gap = plus(&x.off, &y.off, -1.0);
    let v = gap.as_deref().unwrap_or(&d);
    if let Some(why) = &v.why {
        return Verdict::Unsettled(why.clone());
    }
    // each number at the end that makes `x - y` least, or greatest
    let end = |most: bool| -> Sizes {
        v.of.iter().map(|(l, m)| {
            let off = if (*m > 0.0) == most { l.hi } else { l.lo };
            (l.name.clone(), (l.clone(), off))
        }).collect()
    };
    let (lo, hi) = v.span();
    let c = x.c - y.c;
    let slack = SLACK * size.max(x.c.abs()).max(y.c.abs()).max(lo.abs()).max(hi.abs());
    let (lo, hi) = (c + lo, c + hi);
    // the error the ends carry is within them already: what holds holds with it, and what fails
    // fails without it
    let over = 2.0 * v.err;
    let said = |holds: bool, fails: bool, at: Sizes| match (holds, fails) {
        (true, _) => Verdict::Holds(at),
        (_, true) => Verdict::Fails(at),
        _ => Verdict::Unsettled("it falls within the rounding of what is measured".to_string()),
    };
    match op {
        Cmp::Ge => said(lo >= -slack, lo + over < -slack, end(false)),
        Cmp::Gt => said(lo > slack, lo + over <= slack, end(false)),
        Cmp::Le => said(hi <= slack, hi - over > slack, end(true)),
        Cmp::Lt => said(hi < -slack, hi - over >= -slack, end(true)),
        Cmp::Eq => {
            let most = hi.abs() >= lo.abs();
            let far = hi.abs().max(lo.abs());
            said(far <= slack, far - over > slack, end(most))
        }
        Cmp::Ne if lo > slack => Verdict::Holds(end(false)),
        Cmp::Ne if hi < -slack => Verdict::Holds(end(true)),
        // the two are one somewhere between the ends
        Cmp::Ne => {
            let k = if hi > lo { (-lo / (hi - lo)).clamp(0.0, 1.0) } else { 0.0 };
            let at = v.of.iter().map(|(l, m)| {
                let (a, b) = if *m > 0.0 { (l.lo, l.hi) } else { (l.hi, l.lo) };
                (l.name.clone(), (l.clone(), a + k * (b - a)))
            }).collect();
            Verdict::Fails(at)
        }
    }
}

/// Whether `c`, or `not c`, holds at the sizes `at`, its sides all sums.
fn stands(c: &Cond, not: bool, cmp: Compared, size: f64, at: &Sizes) -> Result<bool, ExprError> {
    Ok(match c {
        Cond::Not(a) => stands(a, !not, cmp, size, at)?,
        Cond::And(a, b) | Cond::Or(a, b) => {
            let (p, q) = (stands(a, not, cmp, size, at)?, stands(b, not, cmp, size, at)?);
            if matches!(c, Cond::And(..)) != not { p && q } else { p || q }
        }
        _ => {
            let (op, x, y) = cmp(c)?;
            let still = |a: &Aff| Aff { off: a.varies().and_then(|v| {
                Varies { err: v.err, ..Varies::default() }.kept()
            }), c: a.sized(at), ..a.clone() };
            // one not told apart from failing is not said to fail
            !matches!(least(if not { negated(op) } else { op }, &still(&x), &still(&y), size),
                      Verdict::Fails(_))
        }
    })
}

/// What `a` comes to at the sizes `at`.
pub fn value_at(a: &Aff, at: &Sizes) -> f64 { a.sized(at) }

/// A scope where every name is an unknown, a length: what a text says is asked with no drawing.
struct Anyone;

impl Env for Anyone {
    fn value(&self, name: &str) -> Option<Aff> { Some(Aff::free(name, Dim::LENGTH)) }
}

/// `text`, which reads numbers with limits (`OFF`), worked out in the unit it is written in, and that
/// unit.
fn read(text: &str) -> Option<(Aff, Units)> {
    let first = &text[text.find(OFF)?..];
    let unit: String = first[first.find('(')? + 1..first.find(',')?].chars()
        .skip_while(|c| !c.is_ascii_alphabetic()).collect();
    let units = Units::with_length(unit.trim()).ok()?;
    Some((super::eval_in(&super::parse_in(text, units).ok()?.body, &Anyone).ok()?, units))
}

/// Whether a text reads a number with limits.
pub fn has_limits(text: &str) -> bool { text.contains(OFF) }

/// `text` as its source would write it: what is stated, and its limits, `22mm +/- 0.1mm`; one no sum
/// says the limits of has `+/- ...`.  A text that reads none is itself.
pub fn unlimited(text: &str) -> String {
    let Some((a, units)) = read(text) else { return text.to_string() };
    let t = stated_text(&a, units);
    match a.varies() {
        Some(v) if v.why.is_none() => match v.span() {
            (lo, hi) if lo == -hi => format!("{t} {SPELLED} {}", said(hi, units)),
            (lo, hi) => format!("{t} {SPELLED} ({}, {})", said(lo, units), said(hi, units)),
        },
        Some(_) => format!("{t} {SPELLED} ..."),
        None => t,
    }
}

/// The limits `text` is drawn with beside what it is stated as: ` ±0.1mm`, ` +0.021mm/0mm`, the upper
/// first as a drawing has them.  Nothing where it reads none.
pub fn drawn(text: &str) -> String {
    let Some((a, units)) = read(text) else { return String::new() };
    let Some(v) = a.varies() else { return String::new() };
    let signed = |v: f64| format!("{}{}", if v > 0.0 { "+" } else { "" }, said(v, units));
    match v.span() {
        _ if v.why.is_some() => " ±...".to_string(),
        (lo, hi) if lo == -hi => format!(" ±{}", said(hi, units)),
        (lo, hi) => format!(" {}/{}", signed(hi), signed(lo)),
    }
}

/// What a dimension is stated as, by its text, with no limits: `20mm`, or over an unknown.
pub fn stated_of(text: &str) -> String {
    read(text).map_or_else(|| text.to_string(), |(a, units)| stated_text(&a, units))
}

fn stated_text(a: &Aff, units: Units) -> String {
    let c = a.dim.number_text(format!("{:.9e}", a.c).parse().unwrap_or(a.c) + 0.0, units);
    match &a.free {
        None => c,
        Some(n) if a.m == 1.0 && a.c == 0.0 => n.clone(),
        Some(n) if a.m == 1.0 => format!("{n} + {c}"),
        Some(n) => format!("{} * {n} + {c}", a.m),
    }
}

impl Ast {
    /// The names of the numbers with limits the expression reads.
    pub fn limits(&self) -> BTreeSet<String> {
        let mut out = BTreeSet::new();
        self.each(&mut |a| if let Ast::Off(l) = a { out.insert(l.name.clone()); });
        out
    }

    /// Every part of the expression, itself first.
    fn each(&self, f: &mut impl FnMut(&Ast)) {
        f(self);
        match self {
            Ast::Neg(a) | Ast::As(_, _, a) | Ast::Of(_, _, a) => a.each(f),
            Ast::Bin(_, a, b) | Ast::If(_, a, b) => { a.each(f); b.each(f) }
            Ast::Within(a, lo, hi) => {
                a.each(f);
                if let Some(lo) = lo { lo.each(f) }
                hi.each(f)
            }
            Ast::Call(_, args) => args.iter().for_each(|a| a.each(f)),
            Ast::Num(..) | Ast::Var(_) | Ast::Measure(..) | Ast::Off(_) => {}
        }
    }
}

// Object file schema.
crate::choice!(Verdict { Holds(a0), Fails(a0), Unsettled(a0) });
crate::record!(Limits { name, stated, lo, hi });
crate::record!(Varies { of, err, why });
