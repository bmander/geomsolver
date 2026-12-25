//! **A joint's value, read** (#398 D, [0.332]): `fix(value == -0.5 * a.value) b` turns `b` half as
//! far as `a`, the other way.  A joint's value is its real movement wherever it is written: the
//! angle a turn or a screw has turned, the length a slide has gone.  Settled here, on the
//! flattener's statements and before anything reads a number, so a row, a solid placed, a drive
//! and an instant followed all work out one text:
//!
//! * **what is stated** is held to that: a value beside a ratio other than 1, or beside a slide's
//!   advance, says the movement twice, and an angle for a slide says none.  Refused with what to
//!   drop and what the value would then be, so no document changes what it means in silence.
//! * **what is read** (`Expansion::joint_reads`) is written in as the text that joint's value is.
//!   Joints reading one another are a linear system in their values, solved here (`solved`), as
//!   two equations in two unknowns are: neither is worked out first.
//! * **as the shared roll runs** a joint that states no value moves by its ratio or its advance,
//!   one stated outright turns with the roll from where it is stated, and one reading others
//!   moves as they do: the rate of its text in theirs (`Rate`), so a train written as relations
//!   between values is the train written with ratios.
//!
//! `motions` then lowers the joint by the numbers found here (`Moved`): the node's own ratio and
//! advance, and the instant of the roll at which it has moved by its value.
use crate::expr::{Ast, Op};
use crate::ir::{Operation, Statement};
use crate::model::Sketch;
use crate::syntax::{num, ref_text, slide_roll, Arg, OpArg, RelationForm, Span, StmtId};
use crate::units::Dim;
use super::{Code, Diag};
use std::collections::{BTreeMap, BTreeSet};

/// How a jointed frame whose value is stated moves, for `motions` to lower it by.
#[derive(Clone, Debug)]
pub(super) struct Moved {
    /// Radians it turns a radian of the roll, and how far it goes along its axis a turn of it.
    pub(super) ratio: f64,
    /// `None` for a screw's or a turn's own, as it is stated, times `ratio`.
    pub(super) advance: Option<f64>,
    /// Why no reading over the roll reads it, where nothing says how it moves as the roll runs.
    pub(super) still: Option<String>,
}

/// A number of a joint as a `fix` states it.
#[derive(Clone, Copy, PartialEq)]
enum Number {
    Left,
    Stated(f64),
    Unknown,
}

/// How far a joint moves as the shared roll runs, in its value's unit a degree of the roll.
#[derive(Clone)]
enum Rate {
    Is(f64),
    /// It runs over this declared parameter, which the roll stands for (#391 S5).
    Driven,
    None(String),
}

struct Joint {
    ratio: Number,
    advance: Number,
    /// Its value as settled, with where it is written.
    value: Option<(String, Span, StmtId)>,
    /// Whether a value's statement of it was refused, which is said once.
    failed: bool,
}

impl Joint {
    fn slides(&self) -> bool {
        self.ratio == Number::Stated(0.0)
    }

    fn dim(&self) -> Dim {
        if self.slides() { Dim::LENGTH } else { Dim::ANGLE }
    }
}

/// What a joint's value comes to: its text over what the drawing states, and its rate.
#[derive(Clone)]
struct Value {
    text: String,
    rate: Rate,
    /// A joint it reads, itself or through another, that states no value: at rest in the drawing
    /// and moved by the roll alone.
    unstated: Option<String>,
}

/// Every text a statement works a number out of.
fn texts(op: &mut Operation) -> Vec<&mut String> {
    fn arg(a: &mut Arg) -> Option<&mut String> {
        match a {
            Arg::Dim { text, .. } | Arg::SeedExpr { text, .. } => Some(text),
            _ => None,
        }
    }
    match op {
        Operation::Relation(r) => match &mut r.form {
            RelationForm::Written(w) => {
                crate::flatten::written_texts(w).into_iter().map(|(t, _)| t).collect()
            }
            RelationForm::Canonical { args, bound, .. } => args.iter_mut().flatten()
                .chain(bound.iter_mut().filter_map(|(_, hi)| hi.as_mut()))
                .filter_map(arg).collect(),
        },
        Operation::Decl(d) => {
            let d = &mut **d;
            let mut out: Vec<&mut String> = Vec::new();
            out.extend(d.sweep.iter_mut().flat_map(|s| s.args_mut()).filter_map(arg));
            out.extend(d.computed.iter_mut().flatten().map(|(t, _)| t));
            out.extend(d.seed_at.iter_mut().flat_map(|a| a.texts_mut()).map(|(t, _)| t));
            if let Some(s) = &mut d.angular_span {
                out.extend([&mut s.from, &mut s.to].into_iter().filter_map(arg));
                out.extend(s.ease.iter_mut().flat_map(|e| e.args_mut()).filter_map(arg));
            }
            out
        }
        Operation::Measured(m) => m.numbers_mut(),
        Operation::Scenario(s) => s.numbers_mut(),
        Operation::Beam(b) => b.numbers_mut(),
        _ => Vec::new(),
    }
}

/// The joints' numbers the statements' `fix`es state, by their frames' names.
fn joints(body: &[Statement]) -> BTreeMap<String, Joint> {
    let mut out: BTreeMap<String, Joint> = BTreeMap::new();
    for st in body {
        let Operation::Relation(r) = &st.kind else { continue };
        let Some(w) = r.form.written().filter(|w| w.word.text == "fix" && !r.claim) else {
            continue
        };
        let Some(f) = w.ops.first() else { continue };
        for a in &w.args {
            let OpArg::Slot { key, arg } = a else { continue };
            let known = matches!(key.text.as_str(), "ratio" | "advance")
                || key.text == crate::constraints::JOINT_VALUE;
            if !known {
                continue;
            }
            let j = out.entry(ref_text(f)).or_insert(Joint {
                ratio: Number::Left, advance: Number::Left, value: None, failed: false });
            let number = match arg {
                Arg::Seed { value, .. } => Number::Stated(*value),
                _ => Number::Unknown,
            };
            match key.text.as_str() {
                "ratio" => j.ratio = number,
                "advance" => j.advance = number,
                // a second is `motions::values`' to refuse
                _ => if let (Arg::Dim { text, span }, None) = (arg, &j.value) {
                    j.value = Some((text.clone(), *span, st.id));
                },
            }
        }
    }
    out
}

/// The rate `ast` has in `var`, where it is linear in it and by a number alone: `None` where it
/// is not, or where the rate reads a name.
fn rate_in(ast: &Ast, var: &str) -> Option<f64> {
    if !ast.deps().contains(var) {
        return Some(0.0);
    }
    let number = |a: &Ast| crate::expr::eval(a, &BTreeMap::new()).ok()?.number();
    match ast {
        Ast::Var(_) => Some(1.0),
        Ast::Neg(a) => Some(-rate_in(a, var)?),
        Ast::As(_, _, a) => rate_in(a, var),
        Ast::Bin(Op::Add, a, b) => Some(rate_in(a, var)? + rate_in(b, var)?),
        Ast::Bin(Op::Sub, a, b) => Some(rate_in(a, var)? - rate_in(b, var)?),
        Ast::Bin(Op::Mul, a, b) if a.deps().contains(var) => Some(rate_in(a, var)? * number(b)?),
        Ast::Bin(Op::Mul, a, b) => Some(number(a)? * rate_in(b, var)?),
        Ast::Bin(Op::Div, a, b) => Some(rate_in(a, var)? / number(b)?),
        _ => None,
    }
}

/// The joints' values, each worked out once.
struct Values<'a> {
    sk: &'a Sketch,
    /// The joint each name a text reads is the value of.
    reads: &'a BTreeMap<String, String>,
    joints: BTreeMap<String, Joint>,
    made: BTreeMap<String, Value>,
    diags: &'a mut Vec<Diag>,
}

impl Values<'_> {
    fn zero(&self, dim: Dim) -> String {
        format!("0{}", self.unit(dim))
    }

    fn unit(&self, dim: Dim) -> &'static str {
        if dim == Dim::LENGTH { self.sk.units.name() } else { "deg" }
    }

    /// The names of joints' values `text` reads, each with its joint, in name order.
    fn read_by(&self, text: &str) -> Vec<(String, String)> {
        crate::expr::parse_in(text, self.sk.units).map(|p| p.body.deps()).unwrap_or_default()
            .into_iter().filter_map(|n| Some((n.clone(), self.reads.get(&n)?.clone()))).collect()
    }

    /// The joints a joint's stated value reads.
    fn of(&self, f: &str) -> Vec<String> {
        let text = self.joints.get(f).and_then(|j| j.value.as_ref());
        text.map(|(t, ..)| self.read_by(t).into_iter().map(|(_, j)| j).collect())
            .unwrap_or_default()
    }

    fn fail(&mut self, f: &str, code: Code, why: String) {
        let Some(j) = self.joints.get_mut(f) else { return };
        if let (false, Some((_, span, id))) = (j.failed, &j.value) {
            self.diags.push(Diag::within(code, *span, *id, why));
        }
        j.failed = true;
    }

    /// `text` with each joint's value it reads written in, as `of` says it.
    fn written(&self, text: &str, of: impl Fn(&str) -> Option<String>) -> String {
        crate::flatten::substitute_with(text, |w| of(self.reads.get(w)?).map(|t| format!("({t})")))
    }

    /// What `text`, a value of joint `f` with nothing of a joint left in it, is: held to the
    /// movement it says and given its unit, or refused.
    fn typed(&mut self, f: &str, text: String) -> Option<String> {
        let j = &self.joints[f];
        let (want, slides) = (j.dim(), j.slides());
        let own = j.value.as_ref().map(|(t, ..)| t.trim().to_string()).unwrap_or_default();
        let a = match crate::flatten::value_read(&text, &self.sk.held_numbers(),
                                                 &self.sk.declared, self.sk.units) {
            Ok(a) => a,
            Err(m) => {
                self.fail(f, Code::E103, format!("`{own}`: {m}"));
                return None;
            }
        };
        if a.dim == want {
            return Some(text);
        }
        if a.dim.fits(want) {
            return Some(format!("({text}) * 1{}", self.unit(want)));
        }
        let why = match a.dim.require(want, crate::constraints::JOINT_VALUE) {
            _ if slides && a.dim == Dim::ANGLE => format!("`{own}`: `{f}` slides, and its value is \
                how far, a Length: this is Angle"),
            Err(m) => format!("`{own}`: {m}"),
            Ok(()) => return Some(text),
        };
        self.fail(f, Code::E103, why);
        None
    }

    /// Whether joint `f`'s value is the whole of its movement: no ratio but 1 beside it, and no
    /// advance beside a slide's.
    fn whole(&mut self, f: &str) -> bool {
        let j = &self.joints[f];
        let Some((text, ..)) = &j.value else { return true };
        let (text, unit) = (text.trim().to_string(), self.sk.units.name());
        let value = |t: String| format!("`fix({} == {t}) {f}`", crate::constraints::JOINT_VALUE);
        // a literal or a name times a number needs no brackets
        let one = text.chars().all(|c| c.is_alphanumeric() || c == '.' || c == '_');
        let whole = if one { text.clone() } else { format!("({text})") };
        let factor = |k: f64| if k == -1.0 { format!("-{whole}") }
            else { format!("{} * {whole}", num(k)) };
        let angle = crate::flatten::value_read(&self.written(&text, |j| {
            let dim = self.joints.get(j).map_or(Dim::ANGLE, Joint::dim);
            Some(format!("1{}", self.unit(dim)))
        }), &self.sk.held_numbers(), &self.sk.declared, self.sk.units).is_ok_and(|a| a.dim == Dim::ANGLE);
        let why = if j.slides() {
            let state = match (j.advance, angle) {
                (Number::Left, false) => return true,
                (Number::Left, true) => ": state that".to_string(),
                (Number::Stated(a), true) => format!(": leave the advance out, `{f} slides l`, \
                    and state the travel, {}",
                    value(format!("{}{unit} * {whole} / 360deg", num(a)))),
                (Number::Unknown, true) => format!(": leave the advance out, `{f} slides l`, and state \
                    the travel"),
                (_, false) => format!(", which says the whole of it: leave the advance out, \
                                       `{f} slides l`"),
            };
            format!("`{f}` slides, and its value is how far, a Length{state}")
        } else {
            match (j.ratio, j.advance) {
                (Number::Left | Number::Stated(1.0), _) => return true,
                (Number::Stated(r), Number::Stated(a)) if a != 0.0 => format!("`{f}`'s value is \
                    the angle it turns, whatever its ratio, and its ratio is {}: state the ratio \
                    1, the advance {}{unit} and the turn, {}", num(r), num(a / r),
                    value(factor(r))),
                (Number::Stated(r), _) => format!("`{f}`'s value is the angle it turns, whatever \
                    its ratio, and its ratio is {}: state the ratio 1 and the turn, {}", num(r),
                    value(factor(r))),
                (Number::Unknown, _) => format!("`{f}`'s value is the angle it turns, whatever \
                    its ratio, and its ratio is written over an unknown: state the ratio 1, and \
                    the unknown in the value"),
            }
        };
        self.fail(f, Code::E040, why);
        false
    }

    /// What joint `f` comes to where it states no value: at rest, and moved by the roll.
    fn at_rest(&self, f: &str) -> Result<Value, String> {
        let left = || format!("`{f}` states neither its value nor the number it moves by, which \
                               the solve finds: state one, and its value can be read");
        let (dim, rate) = match self.joints.get(f) {
            Some(j) if j.slides() => match j.advance {
                Number::Stated(a) if a != 0.0 => (j.dim(), a / 360.0),
                Number::Stated(_) => return Err(format!("`{f}` neither turns nor slides, and has \
                                                         no value")),
                _ => return Err(left()),
            },
            Some(j) => match j.ratio {
                Number::Stated(r) => (j.dim(), r),
                _ => return Err(left()),
            },
            None => return Err(format!("`{f}` has no joint, and a value is a jointed frame's: \
                                        `{f} turns(r) l`, `{f} spins(r) o`, `{f} slides(a) l`")),
        };
        Ok(Value { text: self.zero(dim), rate: Rate::Is(rate), unstated: Some(f.to_string()) })
    }

    /// The rate of a joint that reads others: `parts`, the rate of its text in each of theirs.
    fn rate(&self, f: &str, parts: &[(&str, Option<f64>)]) -> Rate {
        let mut sum = 0.0;
        for (j, k) in parts {
            match (&self.made[*j].rate, k) {
                (Rate::Driven, _) => return Rate::Driven,
                (Rate::None(why), _) => return Rate::None(why.clone()),
                (Rate::Is(_), None) => return Rate::None(format!("`{f}`'s value is no number \
                    times `{j}`'s, so it goes at no one rate as the roll runs")),
                (Rate::Is(r), Some(k)) => sum += k * r,
            }
        }
        match sum == 0.0 {
            true => Rate::None(format!("`{f}`'s value does not change as the roll runs")),
            false => Rate::Is(sum),
        }
    }

    /// Joint `f`'s value recorded: `text` over what the drawing states, moved at `rate`.
    fn make(&mut self, f: &str, text: String, rate: Rate, unstated: Option<String>) {
        let Some(text) = self.typed(f, text) else { return };
        let runs = crate::expr::parse_in(&text, self.sk.units).map(|p| p.body.deps())
            .unwrap_or_default().into_iter().find(|d| self.sk.parameters.contains_key(d));
        // a joint moved by the roll alone stands at rest in the drawing, whatever the parameter
        if let (Some(over), Some(u)) = (&runs, &unstated) {
            self.fail(f, Code::E103, format!("`{f}` runs over `{over}` and reads `{u}`, which \
                states no value and stands at rest: state `{u}`'s over `{over}` too"));
            return;
        }
        let rate = if runs.is_some() { Rate::Driven } else { rate };
        self.made.insert(f.to_string(), Value { text, rate, unstated });
    }

    /// Every joint of `group`, which read one another, worked out: in one step where it is one
    /// joint that reads no value of its own.
    fn work_out(&mut self, group: &[String]) {
        // what each reads is said where it is read, once
        if group.iter().any(|f| self.joints.get(f).is_some_and(|j| j.failed)) {
            return self.lost(group);
        }
        for f in group {
            for j in self.of(f) {
                if !group.contains(&j) && !self.made.contains_key(&j) {
                    match self.at_rest(&j) {
                        _ if self.joints.get(&j).is_some_and(|j| j.value.is_some()) => {
                            return self.lost(group);
                        }
                        Ok(v) => { self.made.insert(j, v); }
                        Err(why) => {
                            self.fail(f, Code::E080, why);
                            return self.lost(group);
                        }
                    }
                }
            }
        }
        if group.len() > 1 || self.of(&group[0]).contains(&group[0]) {
            return self.solved(group);
        }
        let f = &group[0];
        let (own, ..) = self.joints[f].value.clone().expect("a joint stating its value");
        let of = self.of(f);
        if of.is_empty() {
            let rate = match self.joints[f].slides() {
                false => Rate::Is(1.0),
                true => Rate::None(format!("`{f}` is stated how far it has slid, and not how far \
                                            it goes as the roll runs")),
            };
            return self.make(f, own, rate, None);
        }
        let parts = self.rates(&own, &of);
        let parts: Vec<(&str, Option<f64>)> = of.iter().map(String::as_str).zip(parts).collect();
        let rate = self.rate(f, &parts);
        let text = self.written(&own, |j| self.made.get(j).map(|v| v.text.clone()));
        let unstated = of.iter().find_map(|j| self.made[j].unstated.clone());
        self.make(f, text, rate, unstated);
    }

    /// The rate of `text` in the value of each of `of`.
    fn rates(&self, text: &str, of: &[String]) -> Vec<Option<f64>> {
        let Ok(p) = crate::expr::parse_in(text, self.sk.units) else { return vec![None; of.len()] };
        let names = self.read_by(text);
        of.iter().map(|j| names.iter().filter(|(_, x)| x == j)
            .map(|(n, _)| rate_in(&p.body, n)).sum()).collect()
    }

    /// Every other joint of a group one of which was refused: refused with it, said once.
    fn lost(&mut self, group: &[String]) {
        for f in group {
            if let Some(j) = self.joints.get_mut(f) {
                j.failed = true;
            }
        }
    }

    /// **Joints reading one another** (`a`'s value written over `b`'s and `b`'s over `a`'s): each
    /// is linear in the others', `v = M v + c`, so the values are `(I − M)⁻¹ c`, and their rates
    /// follow what the group reads outside it alike.
    fn solved(&mut self, group: &[String]) {
        let n = group.len();
        let named = group.iter().map(|f| format!("`{f}`")).collect::<Vec<_>>().join(", ");
        let own: Vec<String> = group.iter()
            .map(|f| self.joints[f].value.clone().expect("a joint of a cycle states its value").0)
            .collect();
        let mut m = vec![vec![0.0; 2 * n]; n];
        for i in 0..n {
            for (j, k) in self.rates(&own[i], group).into_iter().enumerate() {
                let Some(k) = k else {
                    self.fail(&group[i], Code::E103, format!("`{}`: the values of {named} are \
                        written over one another, which is solved where each is a number times \
                        the others', and this is no number times `{}`'s", own[i].trim(),
                        group[j]));
                    return self.lost(group);
                };
                m[i][j] = f64::from(u8::from(i == j)) - k;
            }
            m[i][n + i] = 1.0;
        }
        // Gauss–Jordan, each pivot the largest left in its column, against the row it came from
        let scale: Vec<f64> = m.iter().map(|r| r[..n].iter().fold(1.0, |a: f64, v| a.max(v.abs())))
            .collect();
        for k in 0..n {
            let p = (k..n).max_by(|&a, &b| m[a][k].abs().total_cmp(&m[b][k].abs())).unwrap();
            m.swap(k, p);
            let d = m[k][k];
            if d.abs() <= 1e-12 * scale.iter().fold(1.0, |a: f64, v| a.max(*v)) {
                self.fail(&group[0], Code::E103, format!("the values of {named} are written over \
                    one another and settle none of them: state one of itself"));
                return self.lost(group);
            }
            m[k].iter_mut().for_each(|v| *v /= d);
            let row = m[k].clone();
            for (i, r) in m.iter_mut().enumerate().filter(|(i, _)| *i != k) {
                let by = r[k];
                debug_assert!(i != k);
                r.iter_mut().zip(&row).for_each(|(v, w)| *v -= by * w);
            }
        }
        // each with the group's own values at nothing, and what it reads outside written in
        let rest: Vec<String> = own.iter().map(|t| self.written(t, |j| match group
            .iter().any(|g| g == j) {
            true => Some(self.zero(self.joints[j].dim())),
            false => self.made.get(j).map(|v| v.text.clone()),
        })).collect();
        let mut outside: BTreeSet<String> = BTreeSet::new();
        group.iter().for_each(|f| outside.extend(self.of(f)));
        let outside: Vec<String> = outside.into_iter().filter(|j| !group.contains(j)).collect();
        let through: Vec<Vec<Option<f64>>> = own.iter().map(|t| self.rates(t, &outside)).collect();
        let unstated = outside.iter().find_map(|j| self.made[j].unstated.clone());
        let mut done = Vec::new();
        for (i, f) in group.iter().enumerate() {
            let to = self.joints[f].dim();
            let text = (0..n).filter(|&k| m[i][n + k] != 0.0).map(|k| {
                let from = self.joints[&group[k]].dim();
                let (w, c) = (num(m[i][n + k]), &rest[k]);
                match from == to {
                    true => format!("({w}) * ({c})"),
                    false => format!("({w}) * ({c}) * (1{} / 1{})", self.unit(to), self.unit(from)),
                }
            }).collect::<Vec<_>>().join(" + ");
            let parts: Vec<(&str, Option<f64>)> = outside.iter().enumerate().map(|(o, j)| {
                let k = (0..n).map(|k| Some(m[i][n + k] * through[k][o]?)).sum();
                (j.as_str(), k)
            }).collect();
            let rate = match parts.is_empty() {
                true => Rate::None(format!("{named} settle one another's values, and do not \
                                            change as the roll runs")),
                false => self.rate(f, &parts),
            };
            done.push((text, rate));
        }
        for (f, (text, rate)) in group.iter().zip(done) {
            self.make(f, text, rate, unstated.clone());
        }
    }

    /// The joints that state a value, those reading one another together, each after what it reads.
    fn groups(&self) -> Vec<Vec<String>> {
        let stated: Vec<String> = self.joints.iter().filter(|(_, j)| j.value.is_some())
            .map(|(f, _)| f.clone()).collect();
        // what each reaches: a document's trains are short, so closed by rounds
        let mut reach: BTreeMap<&str, BTreeSet<String>> = stated.iter()
            .map(|f| (f.as_str(), self.of(f).into_iter().collect())).collect();
        loop {
            let more: Vec<(&str, BTreeSet<String>)> = reach.iter().filter_map(|(f, r)| {
                let mut all = r.clone();
                r.iter().filter_map(|j| reach.get(j.as_str())).for_each(|x| all.extend(x.clone()));
                (all.len() > r.len()).then_some((*f, all))
            }).collect();
            if more.is_empty() {
                break;
            }
            reach.extend(more);
        }
        let mut out: Vec<Vec<String>> = Vec::new();
        for f in &stated {
            if out.iter().flatten().any(|g| g == f) {
                continue;
            }
            out.push(stated.iter().filter(|g| *g == f || (reach[f.as_str()].contains(*g)
                && reach[g.as_str()].contains(f))).cloned().collect());
        }
        // one that reads another reaches all that one does and more, but in a cycle
        out.sort_by_key(|g| reach[g[0].as_str()].len());
        out
    }
}

/// Every joint's value settled and every read of one written in, in `body`: how each joint whose
/// value is not its shared roll moves, by its frame's name.
pub(super) fn settle(sk: &Sketch, body: &mut Vec<Statement>, reads: &BTreeMap<String, String>,
                     diags: &mut Vec<Diag>) -> BTreeMap<String, Moved> {
    let joints = joints(body);
    if reads.is_empty() && joints.values().all(|j| j.value.is_none()) {
        return BTreeMap::new();
    }
    let mut v = Values { sk, reads, joints, made: BTreeMap::new(), diags };
    let stated: Vec<String> = v.joints.iter().filter(|(_, j)| j.value.is_some())
        .map(|(f, _)| f.clone()).collect();
    for f in &stated {
        // a turn that says its own angle, over nothing of another's, is `motions::values`' to
        // read as it stands: only what this pass changes is judged here
        v.whole(f);
    }
    for group in v.groups() {
        let j = &v.joints[&group[0]];
        let plain = group.len() == 1 && v.of(&group[0]).is_empty() && !j.slides()
            && j.ratio != Number::Left;
        let read = v.reads.values().any(|j| *j == group[0]);
        if !plain || read {
            v.work_out(&group);
        }
    }
    // what the rest of the drawing reads: a joint that states no value, at rest
    let others: BTreeSet<&String> = reads.values().collect();
    let mut none: BTreeMap<&String, String> = BTreeMap::new();
    for j in others {
        if !v.made.contains_key(j) && !v.joints.get(j).is_some_and(|x| x.value.is_some()) {
            match v.at_rest(j) {
                Ok(value) => { v.made.insert(j.clone(), value); }
                Err(why) => { none.insert(j, why); }
            }
        }
    }
    let mut moved: BTreeMap<String, Moved> = BTreeMap::new();
    let mut roll: BTreeMap<String, String> = BTreeMap::new();
    for f in &stated {
        let (j, Some(value)) = (&v.joints[f], v.made.get(f)) else { continue };
        let (per, still) = match &value.rate {
            Rate::Is(r) => (*r, None),
            Rate::Driven => (1.0, None),
            Rate::None(why) => (1.0, Some(why.clone())),
        };
        let own = &j.value.as_ref().expect("stated").0;
        // the instant of the roll at which it has moved by its value: a degree of the joint's own
        // for each of the drawing's units, where it slides
        let at = match j.slides() {
            true => slide_roll(&value.text, sk.units.name()),
            false if value.text == *own => own.clone(),
            false => value.text.clone(),
        };
        let at = if per == 1.0 { at } else { format!("({at}) / {}", num(per)) };
        if j.slides() || per != 1.0 || still.is_some() || j.ratio == Number::Left {
            moved.insert(f.clone(), match j.slides() {
                true => Moved { ratio: 0.0, advance: Some(360.0 * per), still },
                false => Moved { ratio: per, advance: None, still },
            });
        }
        roll.insert(f.clone(), at);
    }
    // a `fix` of a refused value alone says nothing more
    let mut refused: BTreeSet<usize> = BTreeSet::new();
    for (at, st) in body.iter_mut().enumerate() {
        let id = st.id;
        // a joint's own value, at the roll it is read at — or taken out, where it was refused
        if let Operation::Relation(r) = &mut st.kind {
            let claim = r.claim;
            if let Some(w) = r.form.written_mut().filter(|w| w.word.text == "fix" && !claim) {
                let f = w.ops.first().map(ref_text).unwrap_or_default();
                let failed = v.joints.get(&f).is_some_and(|j| j.failed);
                w.args.retain_mut(|a| match a {
                    OpArg::Slot { key, arg: Arg::Dim { text, .. } }
                        if key.text == crate::constraints::JOINT_VALUE =>
                    {
                        if let Some(at) = roll.get(&f) {
                            *text = at.clone();
                        }
                        !failed
                    }
                    _ => true,
                });
                if failed && w.args.is_empty() {
                    refused.insert(at);
                }
            }
        }
        let span = st.span;
        for text in texts(&mut st.kind) {
            let named = v.read_by(text);
            if named.is_empty() {
                continue;
            }
            if let Some(why) = named.iter().find_map(|(_, j)| none.get(j)) {
                v.diags.push(Diag::within(Code::E080, span, id, why.clone()));
            }
            // one refused is said at its own statement: anything of its kind stands for it
            *text = v.written(text, |j| Some(v.made.get(j).map(|x| x.text.clone())
                .unwrap_or_else(|| v.zero(v.joints.get(j).map_or(Dim::ANGLE, Joint::dim)))));
        }
    }
    let mut at = 0..;
    body.retain(|_| !refused.contains(&at.next().expect("a statement's place")));
    moved
}
