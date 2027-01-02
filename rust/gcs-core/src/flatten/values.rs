//! Scoped scalar definitions, dimensional evaluation and text substitution.

use super::*;
use crate::expr::limits::Verdict;
use crate::expr::{Ast, Cmp, Cond};

/// The drawing's unknown a declared number stands for when nothing binds it — a formal no call
/// binds, or an input with no value (`param beta: Angle`) — under its declared dimension.
pub(super) fn free(name: String, ty: Ty) -> Aff {
    Aff::free(name, ty.dim())
}

/// A number worked out for a name declared `ty` — a formal, a typed `param` — taken to be what
/// the declaration says: refused if it said otherwise (`Tooth(a0: 30mm)` is a mistake, not a
/// conversion), and a bare number becomes one of that dimension.
pub(super) fn typed(a: Aff, ty: Ty, name: &str) -> Result<Aff, String> {
    a.taken(ty.dim(), name)
}

/// Why a number of quantity `q` with no value is refused ([0.244]): an unknown is a length, an
/// angle or a plain number.
pub(super) fn never_unknown(name: &str, q: crate::units::Quantity) -> String {
    format!("`{name}` is of the type `{}`, which is given and never solved for: an unknown is a \
             `Length`, an `Angle` or a `Scalar`", q.word())
}

/// One definition of a body — a `param` or a group's member — worked out with the rest.
struct Def {
    name: String,
    /// The text after the `:=`.
    text: String,
    span: Span,
    group_ref: bool,
    /// The type a `param` declared, which its value is worked out under.
    ty: Option<Ty>,
    /// A number of an instance the body writes, read from outside it (`shield.top`): worked out
    /// from its call (`members`), not from `text`.
    call: Option<Box<Call>>,
}

/// What a definition read from an instance is worked out from: the call, the number of it read,
/// and the names its call reads, which it waits for.
struct Call {
    inst: crate::syntax::Instance,
    member: String,
    reads: BTreeSet<String>,
    /// Whether the body writes it as a name and nothing else (`alias := sizes`): one that is no
    /// number is the group or the geometry it names, read as such, and nothing is said here.
    named: bool,
}

/// The numbers of a body's instances their components do not give (§8.3).
#[derive(Default)]
struct Withheld {
    /// Each a text of the body reads, with why it does not and whether its preview does
    /// (`Vals::withhold`).
    read: Vec<(String, String, bool)>,
    /// Each a call hands on, by the call and the name its body has for it, with why that body
    /// does not read it (`Vals::keep`).
    handed: Vec<(String, String, String)>,
}

/// Why a name a text reads is out of this component's reach — a document name it must be
/// handed as an argument (E103), or a group member the argument does not have, or its
/// interface does not declare (E101), or a definition that did not work out (E101, already said
/// where it is: `unworked`) — or `None`.  Asked of a dimension's text (`settle_text`), of a pin
/// to a name (`t == s`), of a `when` and of a claim over values alike.
pub(super) fn out_of_reach(name: &str, vals: &Vals, scope: &Scope) -> Option<(Code, String)> {
    if vals.contains_key(name) {
        return None;
    }
    // a definition that did not work out was said where it is (#824): the statement reading it
    // is refused as one reading a name nothing declares is, and nothing more said
    if vals.failed(name) {
        return Some((Code::E101, unworked(name)));
    }
    if let Some(why) = vals.withheld(name, scope.whole) {
        return Some((Code::E101, why.clone()));
    }
    // (nor is it one outside by a name something here has, #1865)
    if !vals.hides(name) && scope.forbidden.contains(name) {
        // a constant of the file is read (#461 PC1): what is out of reach is an unknown, or a
        // number of the caller's alone
        if scope.forbidden.unknown(name) {
            return Some((Code::E103, format!("`{name}` is an unknown of the drawing, and a \
                definition reads only constants: pass it as an argument")));
        }
        return Some((Code::E103, format!("`{name}` is outside this component; pass it as an argument")));
    }
    if name.split_once('.').is_some_and(|(head, _)| scope.groups.contains(head)) {
        return Some((Code::E101, format!("no numeric member `{name}` in the group argument")));
    }
    None
}

/// What a reading of `name` as a number is told besides where `name` is `l.angle` (#46): a line
/// has no number for which way it points, a relation states it, and the number is the relation's.
/// Empty for every other name.
pub(crate) fn bearing_read(name: &str) -> String {
    match name.strip_suffix(".angle") {
        Some(l) if !l.is_empty() => {
            // (one the source cannot write is said by its last part)
            let l = if crate::syntax::hidden(l) { l.rsplit('.').next().unwrap_or(l) } else { l };
            format!("; a line's bearing is stated by a relation, `std.front.u angle(th) {l}`, and \
                     read as that relation's own number, `th`")
        }
        _ => String::new(),
    }
}

/// What a `when` or a set of faces asks the walk about names that are not numbers (#267): what one stands for,
/// as one absolute name, and the faces one names.
pub(super) trait Names {
    fn stands(&self, name: &str) -> Option<String>;
    /// Whether two names, by what each stands for, are names of one face (#1930).
    fn one_face(&self, a: &str, b: &str) -> bool;
    fn faces(&self, name: &str) -> Option<Vec<String>>;
    /// Whether the face `me` (by what its name stands for) is among those `name` names — `None`
    /// where `name` names no faces, as `faces`; each face looked up by its name rather than every
    /// face listed (#994).
    fn among(&self, me: &str, name: &str) -> Option<bool>;
    /// Why the path `name` into a solid names no face of it, eaten or not (W116, #993): `None`
    /// where it names some, or is no such path.
    fn no_face(&self, name: &str) -> Option<(Code, String)>;
    /// Whether two faces, each by what its name stands for, share a point (#625): `None` where
    /// either is no face a solid lists, and why not where they are faces of two solids (#961).
    fn meets(&self, a: &str, b: &str) -> Option<Result<bool, String>>;
    /// Whether a face, by what its name stands for, lies `along` the direction `line` stands for
    /// (#763): `None` where it is no face a solid lists, and why not where it cannot be read.
    fn along(&self, along: expr::Along, face: &str, line: &str) -> Option<Result<bool, String>>;
    /// Whether the drawn point `point` is on the face `face`, each by what its name stands for
    /// (#993): `None` where `face` is no face a solid lists or `point` is one, and why not where
    /// it cannot be read.
    fn through(&self, point: &str, face: &str) -> Option<Result<bool, String>>;
    /// Whether the comparison `cond`, its numbers written in it, holds of what the faces `of`
    /// measure, each as it is written and by what its name stands for (#993): `None` where one is
    /// no single face a solid lists, and why not where it cannot be decided.
    fn measured(&self, cond: &Cond, of: &[(String, String)]) -> Option<Result<bool, (Code, String)>>;
    /// The faces `every b in of` runs over, by place among the lists kept (#993,
    /// `every::List`), or why it is no set of them.
    fn over(&self, of: &str) -> Result<usize, (Code, String)>;
    /// `ask` with `name` standing for the face at place `k` of the list `over` — for the face the
    /// set asks of, of a list that holds none — and nothing it reads kept.
    fn bound_to(&self, name: &str, over: usize, k: usize, ask: &mut dyn FnMut());
    /// Whether `name` is a face's already: the set's own, or an `every`'s this one stands in.
    fn is_bound(&self, name: &str) -> bool;
    /// Whether the condition `cond`, its numbers written in it, holds of every face of `over`
    /// under the name `bound`, `text` as it is written: `None` where a solid it reads is not
    /// built, or a face cannot be read.
    fn every(&self, text: &str, bound: &str, over: usize, cond: &Cond) -> Option<bool>;
    /// `every` where it cannot be read: how many faces `over` holds, and its answer kept, one no
    /// pose changes.
    fn count(&self, over: usize) -> usize;
    fn fixed(&self, held: bool);
    /// The face a path runs on past (`a.side`, `pad.near.nonsense`), as it is written: a name that
    /// names no face, where what it begins with is one (#993).  `None` of any other name.
    fn past(&self, name: &str) -> Option<String>;
    /// Whether the unknown `name` is a face family's running number (#243 L5).
    fn running(&self, name: &str) -> bool;
}

/// **Conditions decided together** — a `when`'s one (#210), a set of faces' several (#993), as one
/// joined by `and` is — over the numbers in scope, or the code and the words for why the first that
/// cannot be decided cannot: a name nothing in scope gives a number is E101, one that
/// is or reads an unknown of the drawing E040 (the block is made or not before there is a solve
/// to read), two dimensions or a number that is no comparison E103, a measurement E107.
///
/// A name that is no number may still be compared for **identity** (#267): `a != b` holds where
/// the two stand for different things (`Names::stands`), `c in B` where what `c` stands for is
/// one of the faces `B` names, `p in a` where a drawn point is on a face (#993,
/// `Names::through`), `a meets b` where two faces share a point (#625, `Names::meets`),
/// `a parallel l` and `a perpendicular l` where a face lies along a direction or square to it
/// (#763, `Names::along`).  A number on one side and geometry on the other is E103.
///
/// Each is a truth over what it read of faces (#763), every `meets` and `parallel` a `Truth::Read`
/// numbered in the order the walk was asked it, on from one condition to the next, to be decided
/// again where the drawing solves.
pub(super) fn decided_all(
    texts: &[&str],
    env: &Vals,
    scope: &Scope,
    units: Units,
    names: &dyn Names,
) -> Result<Vec<super::Truth>, (Code, String)> {
    let mut next = 0;
    texts.iter().map(|text| {
        let said = |code, e: String| (code, format!("`{text}`: {e}"));
        let c = condition_in(text, env, units, true).map_err(|e| said(Code::E103, e))?;
        decide(&c, env, scope, names, &mut next).map_err(|(code, e)| said(code, e))
    }).collect()
}

/// A condition of a `when` or of a set of faces, decided: its `and`, `or` and `not` as they stand, each read of faces
/// (`meets`, `parallel`, `perpendicular`, a point `in` one) numbered from `next`.  Both sides of an `and` or an
/// `or` are worked out, so a mistake a short circuit would skip is still said.
fn decide(
    c: &Cond,
    env: &Vals,
    scope: &Scope,
    names: &dyn Names,
    next: &mut usize,
) -> Result<super::Truth, (Code, String)> {
    use super::Truth;
    // a path past a face is no face: read as one it was among none, so `in` never held and
    // `not in` always did, in silence (#993)
    if !matches!(c, Cond::And(..) | Cond::Or(..) | Cond::Not(_) | Cond::Every { .. }) {
        let word = match c {
            Cond::Cmp(op, ..) => op.text(),
            Cond::Meets(..) => "meets",
            Cond::Along(w, ..) => w.word(),
            _ => "in",
        };
        if let Some((n, face)) = c.compared().into_iter().filter(|(n, _)| !env.contains_key(*n))
            .find_map(|(n, _)| Some((n, names.past(n)?)))
        {
            return Err((Code::E103, format!(
                "`{n}` names no face: it is a path past the face `{face}`, and `{word}` asks of the \
                 face itself, `{face}`"
            )));
        }
    }
    Ok(match c {
        Cond::And(a, b) | Cond::Or(a, b) => {
            let (p, q) = (decide(a, env, scope, names, next), decide(b, env, scope, names, next));
            let (p, q) = (Box::new(p?), Box::new(q?));
            if matches!(c, Cond::And(..)) { Truth::And(p, q) } else { Truth::Or(p, q) }
        }
        Cond::Not(a) => Truth::Not(Box::new(decide(a, env, scope, names, next)?)),
        Cond::Every { name, of, cond, text } => {
            let held = every(text, name, of, cond, env, scope, names)?;
            *next += 1;
            Truth::Read(*next - 1, held)
        }
        Cond::Meets(..) | Cond::Along(..) => {
            let held = holds(c, env, scope, names)?;
            *next += 1;
            Truth::Read(*next - 1, held)
        }
        Cond::Cmp(..) if !c.measures().is_empty() => {
            // anything drawn but a face is measured of the solved drawing, which is no face's to ask
            let other = c.measures().into_iter().find(|(m, of)| !m.of_a_face()
                || names.faces(&of[0]).is_none() && names.past(&of[0]).is_none()
                    && names.stands(&of[0]).is_some());
            if let Some((m, of)) = other {
                numbers(c, env, scope, names)?;
                return Err((Code::E107, expr::measure_refusal(&m.text(&of))));
            }
            let held = measured_faces(c, env, scope, names)?;
            *next += 1;
            Truth::Read(*next - 1, held)
        }
        // a point asked of a face (#993) is read off the drawing, a name among names is not
        Cond::In(x, y) if let Some(on) = names.stands(x).zip(names.stands(y))
            .and_then(|(p, face)| names.through(&p, &face)) =>
        {
            let held = on.map_err(|why| (Code::E103, format!(
                "`{x} in {y}` asks whether the point `{x}` is on the face `{y}`, and {why}"
            )))?;
            *next += 1;
            Truth::Read(*next - 1, held)
        }
        _ => Truth::Is(holds(c, env, scope, names)?),
    })
}

/// `every bound in of: cond` (#993): asked first of one face as any condition is, for what is
/// wrong with it to be said, and then of them all at once (`Names::every`).
fn every(text: &str, bound: &str, of: &str, cond: &Cond, env: &Vals, scope: &Scope,
    names: &dyn Names) -> Result<bool, (Code, String)> {
    if names.is_bound(bound) {
        return Err((Code::E103, format!(
            "`every {bound} in {of}`: `{bound}` is already the name of a face this condition is \
             asked of, so what it reads would be ambiguous: name the other apart")));
    }
    if env.contains_key(bound) {
        return Err((Code::E103, format!(
            "`every {bound} in {of}`: `{bound}` is a number here, and each face in turn takes the \
             name: call it something else")));
    }
    let over = names.over(of);
    // one spelling, the set's own first statement's (`a in S.faces`): `S` alone is points, the
    // solid's or those on its faces, wherever a name is bound over it
    if !of.ends_with(".faces") && !matches!(&over, Err((code, _)) if *code != Code::W116) {
        return Err((Code::E103, format!(
            "`every {bound} in {of}` asks of faces, and `{of}` alone is points: the faces are \
             `{of}.faces`")));
    }
    let over = over?;
    let one = |k: usize| {
        let mut held = Ok(false);
        names.bound_to(bound, over, k, &mut || {
            held = decide(cond, env, scope, names, &mut 0).map(|t| t.value());
        });
        held
    };
    one(0)?;
    let closed = cond.map_vars(&|n| env.get(n).map(|a| Ast::Num(a.c, a.dim)));
    if let Some(held) = names.every(text, bound, over, &closed) {
        return Ok(held);
    }
    // of a solid not built, or whose boundary does not say: what each comes to, as it is taken
    let mut all = true;
    for k in 0..names.count(over) {
        all &= one(k)?;
    }
    names.fixed(all);
    Ok(all)
}

/// A comparison of what faces measure (#993), `radius(a) == 3mm`, with the numbers it names.
fn measured_faces(c: &Cond, env: &Vals, scope: &Scope, names: &dyn Names)
    -> Result<bool, (Code, String)> {
    let mut of: Vec<(String, String)> = Vec::new();
    for (m, args) in c.measures() {
        let name = &args[0];
        let text = m.text(&args);
        if let Some(face) = names.past(name) {
            return Err((Code::E103, format!(
                "`{name}` names no face: it is a path past the face `{face}`, and `{text}` measures \
                 the face itself, `{}({face})`", m.name())));
        }
        let Some(stands) = names.stands(name) else {
            return Err(out_of_reach(name, env, scope).unwrap_or_else(|| (Code::E101, format!(
                "`{name}` is nothing drawn here, and `{text}` measures a face"))));
        };
        if !of.iter().any(|(n, _)| n == name) {
            of.push((name.clone(), stands));
        }
    }
    numbers(c, env, scope, names)?;
    let closed = c.map_vars(&|n| env.get(n).map(|a| Ast::Num(a.c, a.dim)));
    names.measured(&closed, &of).unwrap_or_else(|| {
        let of = of.iter().map(|(n, _)| n)
            .find(|n| names.faces(n).is_none_or(|f| f.len() != 1)).unwrap_or(&of[0].0);
        Err((Code::E103, format!(
            "`{of}` is not one face, and a radius or an area is one face's: measure the face a set \
             asks of, `{{ a | a in …; radius(a) == 3mm }}`")))
    })
}

/// One comparison or identity of a `when`, decided (`decide` takes `and`, `or` and `not`):
/// identities by what names stand for, comparisons of numbers by `expr::decide`.
fn holds(
    c: &Cond,
    env: &Vals,
    scope: &Scope,
    names: &dyn Names,
) -> Result<bool, (Code, String)> {
    let nothing = |name: &str| no_number(name, env, scope);
    let stands = |name: &str| names.stands(name).ok_or_else(|| nothing(name));
    Ok(match c {
        Cond::And(..) | Cond::Or(..) | Cond::Not(..) | Cond::Every { .. } => {
            unreachable!("`decide` takes a connective")
        }
        Cond::In(x, y) => {
            let me = stands(x)?;
            // no face is among none, so a misspelled path would only ever say no
            if let Some((code, why)) = names.no_face(y) {
                return Err((code, format!("`{x} in {y}` holds of nothing: {why}")));
            }
            let Some(among) = names.among(&me, y) else {
                if names.stands(y).is_none() && !env.contains_key(y.as_str()) {
                    return Err(nothing(y));
                }
                return Err((Code::E103, format!(
                    "`{y}` names no faces: `{x} in {y}` asks whether `{x}` is one of a solid's \
                     faces, as `B` is in `A round(r) B`"
                )));
            };
            // what is no face is among none, and is asked of one face or not at all (#993)
            if names.faces(x).is_none() {
                return Err((Code::E103, format!(
                    "`{x} in {y}` asks whether the face `{x}` is one of `{y}`'s, and `{x}` is no \
                     face: a point is asked of one face, a set's own (`{{ a | a in …; {x} in a }}`)"
                )));
            }
            among
        }
        Cond::Meets(x, y) => {
            let (p, q) = (stands(x)?, stands(y)?);
            names.meets(&p, &q).ok_or_else(|| (Code::E103, format!(
                "`{x} meets {y}` asks whether two faces of a solid share a point, and `{}` is \
                 no face: name the face a set asks of, `{{ a | a in part.faces; … }}`",
                if names.faces(x).is_none() { x } else { y }
            )))?.map_err(|why| (Code::E103, why))?
        }
        Cond::Along(w, x, y) => {
            let (p, q) = (stands(x)?, stands(y)?);
            match names.along(*w, &p, &q) {
                Some(Ok(held)) => held,
                Some(Err(why)) => return Err((Code::E103, format!(
                    "`{x} {} {y}` asks how the face `{x}` lies along `{y}`, and {why}", w.word()
                ))),
                None => return Err((Code::E103, format!(
                    "`{x} {} {y}` asks how a face lies along a direction, and `{x}` is no face: \
                     name the face a set asks of, `{{ a | a in part.faces; … }}`", w.word()
                ))),
            }
        }
        Cond::Cmp(op @ (Cmp::Eq | Cmp::Ne), Ast::Var(x), Ast::Var(y))
            if !env.contains_key(x.as_str()) || !env.contains_key(y.as_str()) =>
        {
            if let Some(n) = [x, y].into_iter().find(|n| env.contains_key(n.as_str())) {
                let other = if n == x { y } else { x };
                stands(other)?;
                return Err((Code::E103, format!(
                    "`{n}` is a number and `{other}` is drawn: `{}` compares two numbers, or two \
                     names for what they stand for",
                    op.text()
                )));
            }
            let (p, q) = (stands(x)?, stands(y)?);
            (p == q || names.one_face(&p, &q)) == (*op == Cmp::Eq)
        }
        Cond::Cmp(..) => {
            numbers(c, env, scope, names)?;
            expr::decide_in(c, env).map_err(|e| {
                let code = if e.fault == expr::Fault::Measure { Code::E107 } else { Code::E103 };
                (code, e.message)
            })?
        }
    })
}

/// That every name the numbers of the comparison `c` read is a number the document states, or the
/// code and the words for why the first that is not is not.
fn numbers(c: &Cond, env: &Vals, scope: &Scope, names: &dyn Names) -> Result<(), (Code, String)> {
    for name in c.deps() {
        match env.get(&name).map(|a| a.free.as_deref()) {
            None if names.stands(&name).is_some() => {
                return Err((Code::E103, drawn_compared(&name)));
            }
            None => return Err(no_number(&name, env, scope)),
            Some(Some(u)) => {
                // a law of the station is an expression in its running number; the
                // station itself, what is made of it, is one shape over the whole run
                if names.running(u) {
                    // the formal by its own name, never the station's key for it
                    let mine = u.rsplit('.').next() == Some(name.as_str());
                    let what = if mine { "is" } else { "reads" };
                    return Err((Code::E040, format!(
                        "`{name}` {what} a face family's running number, and a `when` is \
                         made once, for the whole run: a law that changes with it is one \
                         expression (`min`, `max` and `abs` say one in pieces)"
                    )));
                }
                return Err((Code::E040, format!(
                    "{} an unknown of the drawing, and a `when` is decided before the \
                     solve: compare numbers the document states",
                    expr::reads_unknown(&name, u)
                )));
            }
            Some(None) => {}
        }
    }
    Ok(())
}

/// Why `name`, which is drawn, is no number a condition compares.
pub(super) fn drawn_compared(name: &str) -> String {
    format!("`{name}` is drawn, not a number: a drawn thing is compared with another by `==` or \
             `!=`, or put among faces by `in`")
}

/// Why `name`, which nothing here gives a number or a thing drawn, is refused.
pub(super) fn no_number(name: &str, env: &Vals, scope: &Scope) -> (Code, String) {
    out_of_reach(name, env, scope).unwrap_or_else(|| (Code::E101, format!(
        "`{name}` is not a number here, nor anything drawn — nothing in scope gives it one"
    )))
}

/// Whether a claim over values holds as stated (#596), what is found of it over the limits of what
/// it reads (#1898), and each name it reads with its value; or the code
/// and the words for why it cannot be decided — a name that is no number here E101, one that is
/// or reads an unknown of the drawing E040 (a value is worked out before the solve), two
/// dimensions compared or a text that is no comparison E103, a measurement E107.
fn claimed(
    text: &str,
    c: &Cond,
    env: &Vals,
    scope: &Scope,
) -> Result<(bool, Option<(Verdict, BTreeSet<String>)>, Vec<(String, super::Valued)>),
              (Code, String)> {
    let said = |code, e: String| (code, format!("`{text}`: {e}"));
    if c.names_geometry() {
        return Err(said(Code::E103, "a claim over values compares numbers; `in`, `meets`, \
            `parallel` and `perpendicular` ask of faces, and are a set of faces' conditions".into()));
    }
    let mut reads = Vec::new();
    for name in c.deps() {
        match env.get(&name) {
            None => {
                let (code, e) = out_of_reach(&name, env, scope).unwrap_or_else(|| (Code::E101,
                    format!("`{name}` is not a number here: a claim over values compares the \
                             numbers the document names{}", bearing_read(&name))));
                return Err(said(code, e));
            }
            Some(Aff { free: Some(u), .. }) => {
                return Err(said(Code::E040, format!(
                    "{} an unknown of the drawing, and a claim over values is judged before the \
                     solve: a relation claims what the solve gives",
                    expr::reads_unknown(&name, u)
                )));
            }
            Some(a) => reads.push((name, super::Valued { value: a.c, dim: a.dim })),
        }
    }
    let refused = |e: expr::ExprError| {
        let code = if e.fault == expr::Fault::Measure { Code::E107 } else { Code::E103 };
        said(code, e.message)
    };
    let holds = expr::judge_in(c, env).map_err(refused)?;
    // over every size within the limits of what it reads, where any has limits (#1898)
    let within = expr::limits::judge_within(c, env, None, 0.0).map_err(refused)?;
    Ok((holds, within, reads))
}

/// **A block's head that measures the solved drawing, read where it stands** (#1056): a count's
/// arithmetic, or a `when`'s condition, and the numbers it reads beside what it measures — or why
/// it is neither, as `measured` says of a claim: a name that is no number here, one reading an
/// unknown, two dimensions compared, or a count that comes to a length or an angle.
pub(super) fn measured_head(text: &str, when: bool, env: &Vals, scope: &Scope, units: Units)
    -> Result<(super::Head, BTreeMap<String, Aff>), (Code, String)>
{
    use super::Head;
    let said = |code, e: String| (code, format!("`{text}`: {e}"));
    let head = if when {
        condition_in(text, env, units, false).map(Head::When)
    } else {
        parsed(text, env, units).map(|p| Head::Count(p.body))
    }.map_err(|e| said(Code::E103, e))?;
    let (what, deps) = match &head {
        Head::Count(a) => ("a count", a.deps()),
        Head::When(c) => ("a `when`", c.deps()),
    };
    let mut numbers = BTreeMap::new();
    for name in deps {
        match env.get(&name) {
            None => {
                let (code, e) = out_of_reach(&name, env, scope).unwrap_or_else(|| (Code::E101,
                    format!("`{name}` is not a number here: {what} that measures reads the \
                             numbers the document names and what it measures of the solved \
                             drawing")));
                return Err(said(code, e));
            }
            Some(Aff { free: Some(u), .. }) => {
                return Err(said(Code::E040, format!(
                    "{} an unknown of the drawing: {what} reads the document's own numbers and \
                     what it measures of the solved drawing",
                    expr::reads_unknown(&name, u)
                )));
            }
            Some(a) => {
                if let Some(v) = a.varies() {
                    return Err(said(Code::E040, expr::limits::decides(v)));
                }
                numbers.insert(name, a.clone());
            }
        }
    }
    // its dimensions, which are known before the solve
    let one = |m: expr::Measure, _: &[String]| Ok(Aff::of_dim(1.0, m.dim()));
    match &head {
        Head::Count(a) => {
            let read = expr::eval_measured(a, &numbers, &one)
                .map_err(|e| said(Code::E103, e.message))?;
            if !read.dim.is_scalar() {
                return Err(said(Code::E103, format!("a count is a plain number, and this is {}",
                                                    read.dim.name())));
            }
        }
        Head::When(c) => match expr::decide_measured(c, &numbers, &one) {
            Err(e) if e.fault == expr::Fault::Dimension => {
                return Err(said(Code::E103, e.message));
            }
            _ => {}
        },
    }
    Ok((head, numbers))
}

/// **A claim over measurements, read where it stands** (#940): the numbers its condition `c`
/// reads beside what it measures — or why it cannot be judged, as `claimed` says of a claim over
/// values: a name that is no number here, one reading an unknown, or a side of one dimension
/// compared with a side of another, which is known before the solve (a measurement is a length
/// or an angle, so `length(post) <= 96` is said here).
fn measured(text: &str, c: &Cond, env: &Vals, scope: &Scope)
    -> Result<BTreeMap<String, Aff>, (Code, String)>
{
    let said = |code, e: String| (code, format!("`{text}`: {e}"));
    let mut numbers = BTreeMap::new();
    for name in c.deps() {
        match env.get(&name) {
            None => {
                let (code, e) = out_of_reach(&name, env, scope).unwrap_or_else(|| (Code::E101,
                    format!("`{name}` is not a number here: a claim compares the numbers the \
                             document names and what it measures of the solved drawing{}",
                             bearing_read(&name))));
                return Err(said(code, e));
            }
            Some(Aff { free: Some(u), .. }) => {
                return Err(said(Code::E040, format!(
                    "{} an unknown of the drawing: a claim over measurements compares them with \
                     the document's own numbers, and a relation claims what the solve gives",
                    expr::reads_unknown(&name, u)
                )));
            }
            Some(a) => { numbers.insert(name, a.clone()); }
        }
    }
    if let Err(e) = expr::judge_measured(c, &numbers, &|m, _| Ok(Aff::of_dim(1.0, m.dim()))) {
        if e.fault == expr::Fault::Dimension {
            return Err(said(Code::E103, e.message));
        }
    }
    Ok(numbers)
}

/// Why a number is given no limits where a use states it (`Walk::own_number`).
pub(super) const NO_LIMITS: &str = "a number is given its limits in a drawing or a component, and \
    not in what a relation word, a set or a traced body states: take it as a number, `word(w)`, \
    and give it its limits where that is used";

/// A number worked out while elaborating.
///
/// The language's angle is the degree — `sin(90)` is 1, and every dimension a person reads is in
/// degrees — so a whole turn is `tau = 360`, not 2π.  Keeping `tau` at 2π and the texts in degrees
/// would give two units one name; units say which of the two each is (`expr::CONSTANTS`), so
/// `pi` is the dimensionless constant and `tau` is an **angle**, and `tau == 2 * pi * 1rad`
/// holds where it used to be a coincidence of the same digits.
pub(super) fn value_of<T: Table + ?Sized>(text: &str, env: &T, units: Units) -> Result<f64, String> {
    value_stated(text, env, units).map(|a| a.c)
}

/// `value_of`, and what the number is.
pub(super) fn value_dim<T: Table + ?Sized>(text: &str, env: &T, units: Units)
    -> Result<(f64, crate::units::Dim), String>
{
    value_number(text, env, units).map(|a| (a.c, a.dim))
}

/// `value_number` as it is stated, whatever its limits (#1898): a seed's, a solid's, which no claim
/// is judged over.
pub(super) fn value_stated<T: Table + ?Sized>(text: &str, env: &T, units: Units)
    -> Result<Aff, String>
{
    value_aff(text, env, units).map(Aff::as_stated).and_then(|a| one(a, text))
}

/// A text that comes to a number and to nothing in terms of an unknown, with what it is.
pub(super) fn value_number<T: Table + ?Sized>(text: &str, env: &T, units: Units)
    -> Result<Aff, String>
{
    one(value_aff(text, env, units)?, text)
}

/// `a`, what `text` comes to, where it is one plain number.
fn one(a: Aff, text: &str) -> Result<Aff, String> {
    if let Some(v) = a.varies() {
        return Err(expr::limits::one_number(v, text));
    }
    match a.free {
        None => Ok(a),
        Some(free) => Err(format!(
            "`{free}` is not a number here — a component's parameters are, and the document's \
             dimensions are not"
        )),
    }
}

/// The same, keeping what it *is* beside what it is worth — and what it is *in terms of*: a
/// text over a formal left unbound comes to an affine value in that unknown (`bind`), which a
/// `param`, an argument to a nested instance and a dimension all carry on.  Only a caller that
/// needs a number (`value_of`: a seed, a count, an index) refuses one.
///
/// A `param`'s dimension has to survive into the names that read it, or `R := m * N / 2`
/// would forget that `m` was declared a `Length` and `Rt := R + m` would read as a plain
/// number added to a length — the very thing the check exists to catch, missed because the check
/// threw the answer away.
pub(crate) fn value_aff<T: Table + ?Sized>(
    text: &str,
    env: &T,
    units: Units,
) -> Result<Aff, String> {
    value_read(text, env, &BTreeMap::new(), units)
}

/// `value_aff`, where the text may be one a scope wrote over an unknown of the drawing (`(0.3 * m
/// + 0.05mm)`, `of_vals`) and is read in a scope that binds none: each unknown it reads is what
/// its declaration says, as it was where the text was written (`expr::declared_reads`).
pub(crate) fn value_read<T: Table + ?Sized>(
    text: &str,
    env: &T,
    unknowns: &BTreeMap<String, crate::model::Declared>,
    units: Units,
) -> Result<Aff, String> {
    match value_limited(text, env, unknowns, units)? {
        a if a.unminted() => Err(expr::limits::NOT_WHOLE.to_string()),
        a => Ok(a),
    }
}

/// `value_aff` of a whole number that may be given its limits where it stands (#1898), `w := 20mm
/// +/- 0.1mm`: one number, known by `name`.
pub(crate) fn value_minted<T: Table + ?Sized>(text: &str, env: &T, units: Units, name: &str)
    -> Result<Aff, String>
{
    value_limited(text, env, &BTreeMap::new(), units).map(|a| a.minted(name))
}

/// `value_read`, limits written in the text left with no name.
fn value_limited<T: Table + ?Sized>(
    text: &str,
    env: &T,
    unknowns: &BTreeMap<String, crate::model::Declared>,
    units: Units,
) -> Result<Aff, String> {
    let t = text.trim();
    if t.is_empty() {
        return Err("nothing to work out".to_string());
    }
    let p = parsed(t, env, units)?;
    // each declared unknown it reads and `env` does not bind, read before `env` rather than
    // added to a copy of it
    let declared = expr::declared_reads(&p.body, |name| env.has(name), unknowns);
    // a group read as a number — `dims.handle_dims` of a module — is said to be one, rather
    // than as a member its owner lacks or a number of no dimension (#594): asked only of a text
    // that does not come to a number
    // a name nothing in scope gives a number is said as one before any arithmetic is done
    // with it (#824): read as the free plain number it would be, `6mm + shieldd_top` failed as
    // a length added to a scalar.  An unknown the scope *bound* — a formal left unbound, a param
    // over one — carries on; a name nothing binds is the document's, and a component's numbers
    // cannot read it
    let unbound = p.body.deps().into_iter()
        .find(|n| !env.has(n) && !declared.contains_key(n) && !env.binds(n));
    if let Some(n) = unbound {
        return Err(unbound_read(&n, env, &declared));
    }
    let a = expr::eval_in(&p.body, &Over { own: &declared, env }).map_err(|e| e.to_string())?;
    match a.stated() {
        Some(v) if !v.is_finite() => Err(format!("comes to {v}")),
        _ => Ok(a),
    }
}

/// The text `t` parsed.  One a name alone keeps from parsing, where a condition is asked
/// (`if(hit, a, b)`), reads that name where it is a definition that did not work out: what it was
/// for is said there (#1855), and what else the text gets wrong here.
fn parsed<T: Table + ?Sized>(t: &str, env: &T, units: Units) -> Result<expr::Parsed, String> {
    expr::parse_in(t, units).or_else(|_| {
        let p = expr::parse_named_in(t, units, &|n| env.failed(n))?;
        let read = p.body.deps().into_iter().find(|n| env.failed(n));
        Err(unworked(&read.unwrap_or_default()))
    })
}

/// A condition parsed, `faces` a set of faces' or a `when`'s, as `parsed` reads a number's text.
fn condition_in(t: &str, env: &Vals, units: Units, faces: bool) -> Result<Cond, String> {
    let strict = match faces {
        true => expr::parse_face_condition_in(t, units),
        false => expr::parse_condition_in(t, units),
    };
    strict.or_else(|_| {
        let c = expr::condition_named_in(t, units, faces, &|n| env.failed(n))?;
        let read = c.deps().into_iter().find(|n| env.failed(n));
        Err(unworked(&read.unwrap_or_default()))
    })
}

/// Why `n`, a name `value_read` reads that nothing in scope binds, gives no number: a definition
/// that did not work out (said where it is, `UNWORKED`), a group, a member a group or a vector
/// does not have (`o.z` of `o := (1, 2)`), or nothing in scope.
fn unbound_read<T: Table + ?Sized>(n: &str, env: &T, declared: &BTreeMap<String, Aff>) -> String {
    if env.failed(n) {
        return unworked(n);
    }
    if let Some(why) = env.not_given(n) {
        return why;
    }
    // a list with no items has no member a source could read
    let empty = |list: &str| env.under(&format!("{list}.")).into_keys()
        .eq([format!("{list}.{}", crate::syntax::NO_ITEMS)]);
    if empty(n) {
        return format!("`{n}` is a list with no items, and a list is not a number");
    }
    let under = env.under(&format!("{n}."));
    if !under.is_empty() {
        // the first a source can write: neither a list's item nor what an empty list is known by
        let one = under.keys().find(|k| is_reference(k))
            .map_or(String::new(), |k| format!(": read one of its members, as `{k}`"));
        return format!("`{n}` is a group, and a group is not a number{one}");
    }
    if let Some(why) = no_member(n, env, declared) {
        return why;
    }
    format!("`{n}` is not a number here — nothing in scope gives it one{}", bearing_read(n))
}

/// Why `n` is no member of what it is read past, where that has numbers (`g` has `bore`, not
/// `nosuch`) or is a list of none; `None` for any other name.
pub(super) fn no_member<T: Table + ?Sized>(n: &str, env: &T, declared: &BTreeMap<String, Aff>)
    -> Option<String> {
    let (owner, member) = n.rsplit_once('.')?;
    if env.under(&format!("{owner}.")).into_keys()
        .eq([format!("{owner}.{}", crate::syntax::NO_ITEMS)]) {
        return Some(format!("`{owner}` is a list with no items, and has no `{member}`"));
    }
    let prefix = format!("{owner}.");
    let mut under = env.under(&prefix);
    under.extend(declared.under(&prefix));
    let mut has: Vec<String> = under.keys()
        .filter_map(|k| k.strip_prefix(&prefix))
        .filter(|m| !m.contains('.') && *m != crate::syntax::NO_ITEMS)
        .map(|m| format!("`{m}`"))
        .collect();
    let last = has.pop()?;
    let has = if has.is_empty() { last } else { format!("{} and {last}", has.join(", ")) };
    Some(format!("`{owner}` has {has}, not `{member}`"))
}

/// The words a text reading a definition that did not work out is refused in (#824): marked by
/// `UNWORKED`, so `Walk::diagnostic` says nothing more — the definition's own error is the one.
pub(super) fn unworked(name: &str) -> String {
    format!("`{name}` {UNWORKED}")
}

/// Whether `e` is `unworked`'s: what is wrong was said where a definition it reads is.
pub(super) fn is_unworked(e: &str) -> bool {
    e.contains(UNWORKED)
}

/// The code `e`, why a text gives no number, is said under: E101 where it reads a number of an
/// instance that its component does not give (§8.3), as any other text reading it is told.
pub(super) fn code_of(e: &str) -> Code {
    if e.contains(super::gives::NOT_GIVEN) { Code::E101 } else { Code::E103 }
}

/// See `unworked`.
pub(super) const UNWORKED: &str = "did not work out, and is said where it is defined";

/// A few names of its own, read before a table: the declared unknowns `value_read` adds.
struct Over<'a, T: ?Sized> {
    own: &'a BTreeMap<String, Aff>,
    env: &'a T,
}

impl<T: Table + ?Sized> expr::Env for Over<'_, T> {
    fn value(&self, name: &str) -> Option<Aff> {
        self.own.get(name).cloned().or_else(|| self.env.value(name))
    }
}

/// A dotted name's first segment (`dims` of `dims.handle_dims`).
pub(super) fn head(name: &str) -> &str {
    name.split_once('.').map_or(name, |(h, _)| h)
}

/// Whether a definition's text is a name and nothing else (`sizes`, `dims.handle_dims`).
pub(crate) fn is_reference(text: &str) -> bool {
    text.trim().split('.').all(|seg| {
        let mut chars = seg.chars();
        chars.next().is_some_and(|c| c.is_alphabetic() || c == '_')
            && chars.all(|c| c.is_alphanumeric() || c == '_')
    })
}

/// `text` as the reference it is, a copy's index in it or none (`w`, `part.peg[0].side`): `None`
/// where it is anything else.
fn reference(text: &str, span: Span) -> Option<Ref> {
    let r = Ref::indexed(text.trim(), span);
    let named = std::iter::once(&r.root.text).chain(r.path.iter().filter_map(|s| match s {
        Seg::Field(f) => Some(&f.text),
        _ => None,
    })).all(|n| is_reference(n));
    (named && ref_text(&r) == text.trim()).then_some(r)
}

/// A group's members by their names under `owner` (`dims.bore`), a group written in place
/// listed before its own members (`dims.cyl`, then `dims.cyl.bore`).
pub(super) fn members_of<'a>(
    owner: &str,
    fields: &'a [crate::syntax::InstArg],
    out: &mut Vec<(String, &'a crate::syntax::Name, &'a crate::syntax::InstArg)>,
) {
    for field in fields {
        let Some(label) = &field.label else { continue };
        let name = format!("{owner}.{}", label.text);
        out.push((name.clone(), label, field));
        if let crate::syntax::InstVal::Group(inner) = &field.value {
            members_of(&name, inner, out);
        }
    }
}

/// A group declaration's members (`members_of`): its values.  A material's `fails` is a word the
/// language gives and no value, so it names nothing in scope and is none of them.
pub(super) fn group_members(g: &crate::syntax::GroupDecl)
    -> Vec<(String, &crate::syntax::Name, &crate::syntax::InstArg)>
{
    let mut out = Vec::new();
    members_of(&g.name.text, &g.fields, &mut out);
    if g.material.is_some() {
        out.retain(|(_, label, _)| label.text != crate::model::FAILS);
    }
    out
}

/// A dimension's text with the names in scope written in (`sub`), folded.
///
/// A text that comes out a plain number is replaced by it: the formula was about parameters the
/// flat document no longer has, so printing it back would name things that are not there.  One
/// that still reads a document name — `w / 2` — keeps its form, and the reader keeps their
/// formula.
fn fold(sub: &str, text: &str, units: Units) -> Result<String, String> {
    // nothing of the component's in it: leave it exactly as written, so `h = w / 2` and `3 1/8`
    // reach the document with the form somebody typed
    if sub == text {
        return Ok(text.to_string());
    }
    let p = expr::parse_in(sub, units)?;
    // a measurement comes to a number only once the drawing is solved: kept as written, for
    // the context to read then or to refuse
    if !p.body.measures().is_empty() {
        return Ok(sub.to_string());
    }
    let env: BTreeMap<String, Aff> = BTreeMap::new();
    let evaluated = expr::eval(&p.body, &env);
    if p.body.deps().is_empty() {
        if let Err(e) = &evaluated { return Err(e.to_string()); }
    }
    if let Ok(a) = evaluated {
        if a.stated().is_some_and(f64::is_finite) {
            return Ok(a.whole_text(units));
        }
    }
    Ok(sub.to_string())
}

/// Every identifier the environment knows, replaced by the number it stands for.
///
/// At identifier boundaries, so `flank` in `cos(flank)` is replaced and the `flank` inside
/// `flank_out` is not; and parenthesised, so a negative value does not change what binds to what.
/// `known` is what each unknown a value may be affine in is (`Known`, `of_vals_in`).
pub(super) fn substitute_in<T: Table + ?Sized>(
    text: &str,
    vals: &T,
    units: Units,
    known: Known,
) -> String {
    substitute_with(text, of_vals_in(vals, units, known))
}

/// What the names a value is affine in are, wherever the value is read: a call's formals hold the
/// value and not the name, so only this says the name's dimension there.
#[derive(Clone, Copy, Default)]
pub(super) struct Known<'a> {
    /// Each face family's running number (`Held::names`).
    held: Option<&'a BTreeMap<String, (crate::units::Dim, f64)>>,
    /// Each unknown declared (`Walk::unknowns`): a `param` of no value, a formal left unbound.
    unknowns: Option<&'a BTreeMap<String, crate::model::Declared>>,
}

impl Known<'_> {
    fn dim(&self, name: &str) -> Option<crate::units::Dim> {
        self.held.and_then(|h| h.get(name)).map(|h| h.0)
            .or_else(|| self.unknowns.and_then(|u| u.get(name)).map(|u| u.dim))
    }
}

/// What a word stands for in `vals`, as text: a number, parenthesised; a value affine in the
/// drawing's unknown (a formal left unbound, or a `param` over one) as `(m * name + c)`, or
/// the bare name when that is all it is.  `tau` and `turn` are `expr::CONSTANTS` now, and an
/// angle rather than a number that happens to be 360, so they are left for the evaluator.
fn of_vals<T: Table + ?Sized>(vals: &T, units: Units) -> impl Fn(&str) -> Option<String> + '_ {
    of_vals_in(vals, units, Known::default())
}

/// `of_vals`, knowing what each unknown is (`Known`): a value affine in one of another dimension
/// (`24mm − 12mm·s`, `s` a plain number) writes its coefficient with the dimension the two differ
/// by, since the number reads the name as what it is.
fn of_vals_in<'a, T: Table + ?Sized>(
    vals: &'a T,
    units: Units,
    known: Known<'a>,
) -> impl Fn(&str) -> Option<String> + 'a {
    move |w| {
        let a = vals.value(w)?;
        if let Some(v) = a.number() {
            // a number that knows what it is says so, or `phi + atan2(…)` would read a plain
            // number added to an angle once `phi: Angle` was written in as one
            return Some(format!("({})", a.text(v, units)));
        }
        if a.free.is_none() {
            return Some(format!("({})", a.whole_text(units)));
        }
        let n = a.free.as_ref()?;
        // the constant is of the whole's dimension, so it says so as a number does above, or
        // `(-0.25 * m + 0)` adds a plain number to a length once `m: Length` is written in; and
        // the coefficient of what the whole and the name differ by (`bm * L * B * 40mm`, a fourth
        // power of length over a length), the name's read where it is declared or in the table
        let dim = known.dim(n).or_else(|| vals.value(n)
            .filter(|f| f.free.as_ref() == Some(n) && f.m == 1.0 && f.c == 0.0).map(|f| f.dim));
        let k = dim.map(|d| a.dim.div(d)).filter(|k| !k.is_scalar());
        let m = k.map_or_else(|| crate::syntax::num(a.m), |k| k.number_text(a.m, units));
        Some(match (a.m == 1.0 && k.is_none(), a.c == 0.0 && a.varies().is_none()) {
            (true, true) => n.clone(),
            (_, true) => a.said(format!("({m} * {n})")),
            _ => a.said(format!("({m} * {n} + {}{})", a.dim.number_text(a.c, units),
                                a.off_text(units))),
        })
    }
}

/// An integrand settled (#121): the scope's numbers written in, and the point and tangent it is
/// read at renamed `p` and `t` whatever the document called them — so what reaches the sketch is
/// text over `p.x`, `p.y`, `t.x`, `t.y`, `kappa` and nothing else.  A name it reads that is none of those
/// and no number in scope is refused here, naming it: an energy is over its curve's shape, and an
/// unknown inside one would be a second thing to minimise over.
pub(crate) fn settle_integrand(
    t: &crate::syntax::Integral,
    vals: &Vals,
    units: Units,
) -> Result<String, String> {
    let bound = |w: &str| -> Option<Result<String, String>> {
        let (root, field) = w.split_once('.').unwrap_or((w, ""));
        if t.curvature.as_ref().is_some_and(|n| n.text == root) {
            return Some(match field {
                "" => Ok(crate::variational::CURVATURE.to_string()),
                _ => Err(format!("`{w}`: the curvature is a number, and has no part")),
            });
        }
        let canon = if root == t.point.text {
            "p"
        } else if t.tangent.as_ref().is_some_and(|n| n.text == root) {
            "t"
        } else {
            return None;
        };
        Some(match field {
            "x" | "y" | "z" => Ok(format!("{canon}.{field}")),
            _ => Err(format!(
                "`{w}`: {} has an `x` and a `y`, in space a `z`, and nothing else",
                if canon == "p" { "the point running along the curve" } else { "its tangent" }
            )),
        })
    };
    let no_number = |d: &str| {
        let more = |n: &Option<crate::syntax::Name>, what: &str| {
            n.as_ref().map_or(String::new(), |n| format!(", its {what} `{}`", n.text))
        };
        format!(
            "`{d}` is no number in scope: an integrand reads the point `{}` it runs along{}{} and \
             numbers",
            t.point.text, more(&t.tangent, "tangent"), more(&t.curvature, "curvature"),
        )
    };
    let fault = std::cell::RefCell::new(None);
    let number = of_vals(vals, units);
    let text = substitute_with(&t.body, |w| match bound(w) {
        Some(Ok(c)) => Some(c),
        Some(Err(e)) => {
            fault.borrow_mut().get_or_insert(e);
            None
        }
        None => number(w).or_else(|| {
            // the name it is stated in, of something this integral does not name
            if crate::variational::BOUND.contains(&w) {
                fault.borrow_mut().get_or_insert_with(|| no_number(w));
            }
            None
        }),
    });
    if let Some(e) = fault.into_inner() {
        return Err(e);
    }
    let parsed = expr::parse_in(&text, units)?;
    if !parsed.body.measures().is_empty() {
        return Err("an integrand reads the point it is integrated at, and measures nothing of \
                    the solved drawing"
            .to_string());
    }
    if let Some(d) = parsed.body.deps().iter().find(|d| !crate::variational::BOUND.contains(&d.as_str())) {
        return Err(no_number(d));
    }
    // as it stands: nothing of an integrand is asked for a length
    expr::explicit(&text, crate::units::Dim::SCALAR, units, &|_| None)
}

/// Whether a seed's text reads a scalar of the geometry — `k.center.x`, `pin.y`, `base.r` — which
/// is the one kind of name a seed may keep past the flattener (§6.4): a dotted name, since a
/// param and a formal are bare words and an entity's scalar never is.
pub(super) fn reads_geometry(text: &str, units: Units) -> bool {
    expr::parse_in(text, units)
        .map(|p| p.body.deps().iter().any(|d| d.contains('.')))
        .unwrap_or(false)
}

/// How `substitute_with` reads names (`expr::name_at`): the lexer's, but Unicode letters are a
/// name's, a copy's key is read only at a name's head (`side.#282.0.small` is `side` and the key
/// `#282.0.small`), and none begins straight after a number's digits: the `deg` of `30deg` is its
/// unit, whatever the scope calls `deg` (#1580).
const SUBSTITUTED: expr::NameScan =
    expr::NameScan { unicode: true, keys: true, inner_keys: false, glued: false };


/// `text` with every name `of` answers for written as it says — a name as the expression lexer
/// reads one (`SUBSTITUTED`): a dotted path (`pc.half`) or a block copy's key (`#3.0.w`) is one
/// name, never its head alone, which is what let a second pass find a formal's name inside a
/// name the first had just written — and a measurement's arguments left as written.
pub(crate) fn substitute_with(text: &str, of: impl Fn(&str) -> Option<String>) -> String {
    let b: Vec<char> = text.chars().collect();
    let mut out = String::with_capacity(text.len());
    let mut i = 0usize;
    while i < b.len() {
        let Some(end) = expr::name_at(&b, i, SUBSTITUTED) else {
            out.push(b[i]);
            i += 1;
            continue;
        };
        let word: String = b[i..end].iter().collect();
        // a measurement's arguments are names of geometry, never read as numbers: the call is
        // copied as written
        if let Some((_, close)) = expr::measure_call(&b, &word, end) {
            let stop = (close + 1).min(b.len());
            out.extend(&b[i..stop]);
            i = stop;
            continue;
        }
        match of(&word) {
            Some(t) => out.push_str(&t),
            None => out.push_str(&word),
        }
        i = end;
    }
    out
}

impl<'a> Walk<'a> {
    /// What the unknowns a value may be affine in are (`Known`).
    pub(super) fn known(&self) -> Known<'_> {
        Known { held: Some(&self.held.names), unknowns: Some(&self.unknowns) }
    }

    /// A text with what `substitute` writes in, and — in the symbolic mode — every name that
    /// came to text (`Sym::texts`, looked up through the scope's prefixes like any other name)
    /// written in as well.  A kept text was itself substituted when it was kept, so one pass
    /// is the fixed point.  The identity outside the symbolic mode, but where a face family's
    /// station kept texts over its running number (`Held`), which are written in the same way.
    pub(super) fn subst_sym<T: Table + ?Sized>(&self, text: &str, vals: &T, scope: &Scope)
        -> String {
        if self.sym.is_none() && self.held.texts.is_empty() {
            return text.to_string();
        }
        let of = of_vals_in(vals, self.units, self.known());
        substitute_with(text, |w| of(w).or_else(|| self.kept(w, scope)))
    }

    /// A text with the scope's numbers written in, where it then reads a face family's running
    /// number (`Held`).
    pub(super) fn held_text(&self, text: &str, vals: &Vals, scope: &Scope)
        -> Option<String> {
        if self.held.names.is_empty() {
            return None;
        }
        let of = of_vals_in(vals, self.units, self.known());
        let sub = substitute_with(text, |w| of(w).or_else(|| self.kept(w, scope)));
        expr::parse_in(&sub, self.units)
            .is_ok_and(|p| p.body.deps().iter().any(|n| self.held.names.contains_key(n)))
            .then_some(sub)
    }

    /// A text with the scope's numbers written in, where it reads the geometry a face family's
    /// station was given (`a.x`, `e.p1.y`) and stands in the station: each such number is held
    /// where that geometry stands at each station (`HeldNumber::reads`, #243 L1), so the text is
    /// worked out there whatever it does with them — a product of two, a quotient — as a law in
    /// the running number is (#243 L8).  Outside a station, a text reading joints' values and no
    /// other number of the geometry (`a.value`, #398 D), which the elaborator writes in.  `None`
    /// for any other.
    ///
    /// Each geometry read is made absolute and set aside here, where the number is written and
    /// its names mean what they say (`Checks::dim_reads`): the text is settled again where it is
    /// read, a word's body or an instance's, which sees none of them.
    pub(super) fn station_text(
        &mut self,
        text: &str,
        span: Span,
        vals: &Vals,
        scope: &Scope,
    ) -> Option<String> {
        if !reads_geometry(text, self.units) {
            return None;
        }
        let own = scope.prefix();
        let known = Known { held: Some(&self.held.names), unknowns: Some(&self.unknowns) };
        let of = of_vals_in(vals, self.units, known);
        // the dotted names nothing numeric here answers: the geometry read, each keyed under
        // the copy reading it
        let geometry: BTreeMap<String, String> = expr::parse_in(text, self.units).ok()?.body
            .deps().into_iter()
            .filter(|w| w.contains('.') && of(w).is_none() && self.kept(w, scope).is_none())
            .map(|w| (w.clone(), format!("{own}{w}")))
            .collect();
        // anywhere else the one number of the geometry kept is a joint's value (#398 D)
        let joint = |w: &String| w.ends_with(&format!(".{}", crate::constraints::JOINT_VALUE));
        if self.in_station(scope).is_none() && !(geometry.keys().all(joint) && !geometry.is_empty())
        {
            return None;
        }
        let sub = substitute_with(text, |w| {
            of(w).or_else(|| self.kept(w, scope)).or_else(|| geometry.get(w).cloned())
        });
        for (w, key) in geometry {
            self.checks.dim_reads.push((w, span, scope.clone(), Some(key)));
        }
        let names = expr::parse_in(&sub, self.units).ok()?.body.deps();
        self.checks.settled.extend(names.into_iter().filter(|n| n.contains('.')));
        Some(sub)
    }

    /// A dimension's text, settled: the component's numbers written in, and the names that came
    /// to text as well — in one pass, since a second would find the numbers' names inside the
    /// names it had just written.
    ///
    /// The text after the `:=` is `expr.rs`'s language, so this is where a name written in a body
    /// is resolved (§5): a formal or a `param` reads as its number, or as the unknown it is
    /// (`beta`, `leg.theta`) where nothing bound it.  **A name nothing in scope declares is
    /// E101**: an unknown is declared (`param beta: Angle`, a formal), never made by a name
    /// nobody wrote down, which would turn a misspelling into a degree of freedom.  A dotted
    /// name is left for `resolve` (`note_dim_reads`), which tells a circle's radius from an
    /// instance's unknown once every name is known.
    pub(super) fn settle_text(
        &self,
        text: &str,
        vals: &Vals,
        scope: &Scope,
    ) -> Result<String, (Code, String)> {
        let reads: BTreeSet<String> = match parsed(text, vals, self.units) {
            Ok(p) => p.body.deps(),
            Err(e) if is_unworked(&e) => return Err((Code::E101, e)),
            Err(_) => BTreeSet::new(),
        };
        // a text kept for a name answers for it, though the scope is closed to the name outside
        let reach = |name: &String| self.kept(name, scope).is_none()
            .then(|| out_of_reach(name, vals, scope)).flatten();
        if let Some(e) = reads.iter().find_map(reach) {
            return Err(e);
        }
        // a formal given a text over a face family's running number is that text, whatever the
        // document declares by its name (#398 B)
        let runs = |n: &&String| self.runs(n, vals) && self.kept(n, scope).is_none();
        if let Some(name) = reads.iter().find(runs) {
            return Err((Code::E103, runs_over(name)));
        }
        if let Some(name) = reads.iter().find(|n| self.undeclared(n, vals, scope)) {
            return Err((Code::E101, undefined(name)));
        }
        // a dotted name read in a body (`t.w`, a nested instance's unknown) is made absolute
        // under the instance it is read in; `resolve` judges whether it names anything
        let own = scope.instance_prefix();
        let of = of_vals_in(vals, self.units, self.known());
        let sub = substitute_with(text, |w| {
            of(w).or_else(|| self.kept(w, scope)).or_else(|| {
                let dotted = !own.is_empty() && w.contains('.') && reads.contains(w)
                    && !self.checks.settled.contains(w);
                dotted.then(|| format!("{own}{w}"))
            })
        });
        fold(&sub, text, self.units).map_err(|e| (code_of(&e), e))
    }

    /// What a trace kept as text for a name (`Sym::texts`, through the scope's prefixes).
    pub(super) fn kept(&self, name: &str, scope: &Scope) -> Option<String> {
        scope.prefixes.iter().find_map(|p| self.kept_texts().get(&format!("{p}{name}")).cloned())
    }

    /// The names that came to text, by absolute name: a trace's in the symbolic mode, a face
    /// family's outside it.
    fn kept_texts(&self) -> &BTreeMap<String, String> {
        match &self.sym {
            Some(sym) => &sym.texts,
            None => &self.held.texts,
        }
    }

    /// Whether the absolute name `abs` is one kept as text (`keep_text`).
    pub(super) fn keeps(&self, abs: &str) -> bool {
        self.kept_texts().contains_key(abs)
    }

    /// **The declared parameter a name says** in `scope` (#391 S1): the one the innermost body
    /// that sees it declares, under its absolute name — `hull.v` in the body of `hull`, the
    /// document's `v` at its top level.  A body sees its own and never its caller's: what a
    /// component reads from outside is a formal.
    pub(super) fn parameter(&self, name: &str, scope: &Scope) -> Option<&crate::model::Running> {
        scope.prefixes.iter().find_map(|p| self.parameters.get(&format!("{p}{name}")))
    }

    /// The prefix of the face family's station `scope` stands in, where it stands in one.  A
    /// declared parameter is held too, and is no station's: what it runs is the drawing.
    pub(super) fn in_station(&self, scope: &Scope) -> Option<String> {
        self.held.names.keys().filter(|h| !self.parameters.contains_key(*h))
            .map(|h| crate::model::station_prefix(h))
            .find(|p| scope.instance_prefix().starts_with(p.as_str()))
    }

    /// Whether a bare name is a parameter axis the document declares (#391 S1) and nothing in
    /// scope gives a number — read as a number, which it is not.
    fn runs(&self, name: &str, vals: &Vals) -> bool {
        self.parameters.contains_key(name) && !vals.contains_key(name)
    }

    /// Whether a bare name is one nothing in scope declares — no number or unknown of the scope,
    /// no built-in, no text a trace kept — which is E101 wherever it is read.  A dotted name is
    /// `resolve`'s to judge.
    pub(super) fn undeclared(&self, name: &str, vals: &Vals, scope: &Scope) -> bool {
        // (`is_word`: a block's word is a name where one is defined, `ring := …`)
        crate::syntax::is_word(name) && self.unanswered_here(name, vals, scope)
    }

    /// Whether nothing in scope answers to a name as written — no number or unknown, no
    /// built-in constant, no text a trace kept.  `undeclared` of a bare name; a value's dotted read too.
    pub(super) fn unanswered_here(&self, name: &str, vals: &Vals, scope: &Scope) -> bool {
        !vals.contains_key(name) && !expr::CONSTANTS.iter().any(|(n, ..)| *n == name)
            && self.kept(name, scope).is_none()
    }

    /// A dimension's text settled in place, and its failure said where it is written.  A name
    /// nothing declares refuses the statement (`Checks::refused`), so it never reaches the
    /// expression graph to become an unknown of its own making.
    pub(super) fn settle_dim(
        &mut self,
        text: &mut String,
        span: Span,
        vals: &Vals,
        scope: &Scope,
    ) {
        // limits written in place are of a number nothing names (#1898), the statement's own
        if let Some(t) = self.limits_written(text, span, vals, scope) {
            match t {
                Ok(t) => *text = t,
                Err(e) => {
                    self.checks.refused.push(span);
                    return self.err(code_of(&e), span, format!("`{text}`: {e}"));
                }
            }
        }
        // what it reads is judged once names are known only where the text settles: one it
        // cannot is said here, once
        match self.settle_text(text, vals, scope) {
            Ok(t) => {
                self.note_dim_reads(text, span, vals, scope);
                *text = t;
            }
            Err((code, e)) => {
                // a parameter axis read as a number is refused as a name nothing declares is,
                // so it never becomes an unknown of its own making
                let axis = || expr::parse_in(text, self.units)
                    .is_ok_and(|p| p.body.deps().iter().any(|n| self.runs(n, vals)));
                // (the body of a word reads its numbers by names nothing but it knows, so what is
                // stated of one refused is worked out without them and refused anew, #1970)
                if code == Code::E101 || !self.words.applying.is_empty() || axis() {
                    self.checks.refused.push(span);
                }
                self.err(code, span, format!("`{text}`: {e}"))
            }
        }
    }

    /// The dimension `text`, given its limits where it stands (`20mm +/- 0.1mm`), as the number
    /// it is stated as and how far its size is from it: `None` where it is given none.
    fn limits_written(&mut self, text: &str, span: Span, vals: &Vals, scope: &Scope)
        -> Option<Result<String, String>>
    {
        if !expr::limits::written(text, self.units) {
            return None;
        }
        Some(self.own_number(span, scope).and_then(|name| {
            let a = value_minted(text, vals, self.units, &name)?;
            self.limited(&a);
            Ok(a.whole_text(self.units))
        }))
    }

    /// The name of a number given its limits at `span`, which nothing names: one for each instance
    /// and each copy the statement is drawn in.  What a relation word or a set states is stated by
    /// each of its uses, which nothing here tells apart.
    pub(super) fn own_number(&self, span: Span, scope: &Scope) -> Result<String, String> {
        if self.sym.is_some() || !self.words.applying.is_empty() || self.sets.applying {
            return Err(NO_LIMITS.to_string());
        }
        Ok(expr::Limits::unnamed(scope.prefix(), span.lo))
    }

    /// The numbers with limits `a` reads, known to the drawing (`Expansion::limits`).
    pub(super) fn limited(&mut self, a: &Aff) {
        let Some(v) = a.varies().filter(|_| self.sym.is_none()) else { return };
        for (l, _) in v.of() {
            self.limits.entry(l.name.clone()).or_insert_with(|| l.clone());
        }
    }

    /// Set aside each dotted name a dimension's text reads that nothing numeric in scope answers
    /// to, as written, for `resolve` to judge (`Checks::dim_reads`).  Not in a trace, whose
    /// dimensions read the geometry's numbers as columns of the curve (§6.5).
    pub(super) fn note_dim_reads(&mut self, text: &str, span: Span, vals: &Vals, scope: &Scope) {
        if self.sym.is_some() {
            return;
        }
        let Ok(p) = expr::parse_in(text, self.units) else { return };
        for name in p.body.deps() {
            // a face family's running number, written in as a station's text (#243 L5), is no
            // geometry's
            let held = self.held.names.contains_key(&name) || self.checks.settled.contains(&name);
            if name.contains('.') && !vals.contains_key(&name) && !held {
                self.checks.dim_reads.push((name, span, scope.clone(), None));
            }
        }
    }

    /// Keep a name as text — a value nothing here can work out, written in where it is read.
    /// The symbolic mode's one policy; `false` outside it, where the caller reports instead.
    pub(super) fn keep_text(
        &mut self,
        abs: String,
        text: &str,
        span: Span,
        vals: &Vals,
        scope: &Scope,
    ) -> bool {
        if self.sym.is_some() {
            let t = format!("({})", self.subst_sym(text, vals, scope).trim());
            if let Some(sym) = self.sym.as_mut() {
                sym.texts.insert(abs, t);
            }
            return true;
        }
        // on the sheet, a text over a face family's running number that is not affine in it, or
        // over the geometry a station was given: worked out at each station, so kept as text
        // (#243 L1, L8)
        let kept = self.held_text(text, vals, scope)
            .or_else(|| self.station_text(text, span, vals, scope));
        let Some(t) = kept else { return false };
        self.held.texts.insert(abs, format!("({})", t.trim()));
        true
    }

    /// The unknown a pin is written over, and the number times it and beyond it the pin is, where
    /// its text comes to one affine in it (`s + 120`, `2 * s`).
    fn tie_of(&self, text: &str, vals: &Vals) -> Option<(String, f64, f64)> {
        let a = value_aff(text, vals, self.units).ok()?;
        let name = a.free.filter(|n| a.m != 0.0 && !self.held.names.contains_key(n))?;
        Some((name, a.m, a.c))
    }

    /// One argument, read over the parameters in scope: a dimension's text settled to text, a
    /// seed or a pin settled to its number.
    ///
    /// **The one walk**, because a statement carries its arguments twice — as the operator was
    /// written and in spec order — and both halves are `syntax::Arg`.  Written twice, a new kind
    /// of argument gets settled in one of them and silently keeps the component's own names in
    /// the other.
    pub(super) fn settle_arg(
        &mut self,
        a: &mut crate::syntax::Arg,
        vals: &Vals,
        scope: &Scope,
    ) {
        match a {
            crate::syntax::Arg::Dim { text, span } => self.settle_dim(text, *span, vals, scope),
            crate::syntax::Arg::SeedExpr { text, pinned, span } => {
                let bare = &*expr::bare(text);
                // `t == s` over an unknown — an input nothing binds, a formal left unbound: the
                // contact's parameter *is* that unknown, and every contact pinned to it shares it
                // — and over a chain, `s` on the link a leg stands on is that leg's own number,
                // `k` short of the chain's (#243 L4)
                let on_leg = |a: &Aff| self.held.on_leg.as_ref()
                    .is_some_and(|(h, k)| a.free.as_ref() == Some(h) && a.c == *k);
                let unknown = vals.get(bare).filter(|a| a.m == 1.0 && (a.c == 0.0 || on_leg(a)))
                    .and_then(|a| a.free.clone());
                // a face family's running number is no unknown and no place: the contact is
                // pinned to it, at whatever station the family stands (#243 L1)
                let held = unknown.as_ref().filter(|n| self.held.names.contains_key(*n)).cloned();
                if let (Some(name), true) = (held, *pinned) {
                    *a = crate::syntax::Arg::Tie { name, seed: None, m: 1.0, c: 0.0, span: *span };
                    return;
                }
                // a hint starts where the number is stated; a `fix` holds one
                let number = if *pinned { value_number(text, vals, self.units) }
                    else { value_stated(text, vals, self.units) };
                match (number, unknown) {
                    (Ok(v), _) => {
                        *a = crate::syntax::Arg::Seed { value: v.c, pinned: *pinned, dim: v.dim,
                                                        whose: v.whose() };
                    }
                    (Err(_), Some(name)) if *pinned => {
                        let seed = self.unknowns.get(&name).and_then(|d| d.seed);
                        *a = crate::syntax::Arg::Tie { name, seed, m: 1.0, c: 0.0, span: *span };
                    }
                    // a pin over the swept formal in a trace (`t == u * u`, #248) is a place
                    // the block computes as it runs, kept as text as a dimension's is, for the
                    // tape the trace reads it through
                    (Err(_), _) if *pinned && self.sym.is_some() => {
                        match self.settle_text(text, vals, scope) {
                            Ok(t) => *text = t,
                            Err((code, e)) => self.err(code, *span, format!("`{text}`: {e}")),
                        }
                    }
                    (Err(_), _) if *pinned && self.tie_of(text, vals).is_some()
                        && self.held_text(text, vals, scope).is_none() =>
                    {
                        // `t == s + 120` (#75): the place is worked out from the unknown
                        if let Some((name, m, c)) = self.tie_of(text, vals) {
                            let seed = self.unknowns.get(&name).and_then(|d| d.seed);
                            *a = crate::syntax::Arg::Tie { name, seed, m, c, span: *span };
                        }
                    }
                    (Err(_), _) if self.held_text(text, vals, scope).is_some() => {
                        // a leg's `s` is the chain's, which only a link of a chain the family
                        // runs reads as a place of its run
                        let leg = vals.get(bare).and_then(|a| a.free.as_ref())
                            .and_then(|n| self.held.legs.get(n));
                        let m = match leg {
                            Some(&(k, _)) => format!("`{text}`: the family runs over a chain, and \
                                on its link {k} `s` runs from {k}: a contact pinned to `s` \
                                stands on a chain it runs"),
                            None => format!("`{text}`: a contact in a face family is pinned to \
                                its running number itself, `t == s`, or to a number"),
                        };
                        self.err(Code::E103, *span, m)
                    }
                    (Err(_), _)
                        if out_of_reach(bare, vals, scope).is_none()
                            && self.undeclared(bare, vals, scope) =>
                    {
                        self.checks.refused.push(*span);
                        self.err(Code::E101, *span, undefined(bare))
                    }
                    (Err(e), _) => self.err(code_of(&e), *span, format!("`{text}`: {e}")),
                }
            }
            // a selector written with the name of a `Side` formal reads as the word the instance
            // was given (§9.2): `side: s` inside the body, `s: right` at the call.  A
            // word naming no side in scope is left alone — it is one of the slot's own, and the
            // elaborator checks it against the kind's vocabulary.
            crate::syntax::Arg::Word(w) => {
                if let Some(side) = scope.sides.get(w.as_str()) {
                    *w = side.clone();
                }
            }
            _ => {}
        }
    }

    /// Work out every definition a body declares — `w := 60`, `param bore := 50mm`, a group's
    /// members — before any statement of the body is walked (§6.3).
    ///
    /// A body is a set (spec P2): `h := w / 2` may stand above `w := 60`, so the definitions are
    /// taken in *dependency* order and not in line order — a definition is ready when none of the
    /// names it reads is another of this body still waiting, and the ready ones are worked out
    /// until none is left.  What remains then reads itself, through however many others, which is
    /// the cyclic definitional dependency spec §11 names E041.  A second `w` in one body is the E001
    /// a second `w := point` is, and the first stands (#43.13); a definition that fails is reported
    /// once, where it is written, and the values that read it are left unsaid rather than each
    /// repeating the cause (#45.1).
    ///
    /// **An input nothing binds is an unknown** (`param beta: Angle hint(30deg)`): it goes into
    /// `vals` as the free value an unbound formal is, so everything reading it is written in
    /// terms of it, and into `unknowns` with its seed.  Only the document's own: a module's
    /// numbers are read by files that do not draw it.
    pub(super) fn params(
        &mut self,
        body: &[Stmt],
        vals: &mut Vals,
        scope: &Scope,
    ) {
        let prefix = scope.prefix().to_string();
        let (mut pending, references, mut here) = self.definitions(body, vals, scope, &prefix);
        if !self.nested_members(&mut pending, vals, &mut here) {
            return;
        }
        let mut withheld = Withheld::default();
        let read = self.instance_reads(body, &pending, &here, vals, scope, &mut withheld);
        pending.extend(read);
        withheld.read.into_iter().for_each(|(name, why, own)| vals.withhold(name, why, own));
        withheld.handed.into_iter().for_each(|(taker, name, why)| vals.keep(taker, name, why));
        // the parameters the body declares, which no value reads (#391 S4)
        let running: BTreeSet<String> = body.iter().filter_map(|st| match &st.kind {
            StmtKind::Param(pd) if pd.over().is_some() => Some(pd.name.text.clone()),
            _ => None,
        }).collect();
        if !self.work_out(&pending, vals, scope, &prefix, &running) {
            return;
        }
        self.named_values(&pending, vals, &prefix);
        // a parameter axis's interval may read any number the body defines (#391 S1), and a
        // material's properties are read as one once they are worked out (#510 P3)
        for st in body {
            match &st.kind {
                StmtKind::Param(pd) => {
                    if let Some(over) = pd.over() {
                        self.parameter_axis(pd, over, vals, scope);
                    }
                }
                StmtKind::Group(g) if g.material.is_some() => self.material(g, vals, &prefix),
                _ => {}
            }
        }
        let references: Vec<_> =
            references.into_iter().filter(|(name, _, _)| !vals.contains_key(name)).collect();
        if references.is_empty() {
            return;
        }
        // one table for every alias the body makes, shared; a file's group named by the key
        // the file holds it under, read from nowhere in particular (`file_group`)
        let at = Scope { vals: std::rc::Rc::new(vals.clone()), ..scope.clone() };
        let root = Scope::absolute();
        for (name, reference, absolute) in self.named_first(references, &prefix) {
            let abs = format!("{prefix}{name}");
            self.checks.group_fields.push((abs.clone(), reference.span));
            let read = if absolute { root.clone() } else { self.written_in(&reference, &at) };
            self.aliases.push((abs, reference, read));
        }
    }

    /// **An instance's numbers read from outside it** (`shield.top`, `ball.r`): each one a
    /// statement of the body reads, of an instance the body writes — a formal of its component or
    /// a number its body defines, or one of an instance it writes in turn (`members::offers`) —
    /// a definition of the body, worked out with the rest from the call (`members`).  It waits for
    /// what its call reads (`call_reads`), so `z := uno_z + shield.top` is worked out after the
    /// numbers `shield` is given, and a definition read by the call may not read it back (E041).
    /// One its component does not give (§8.3) is put in `withheld`, with why, and is none but to
    /// the document's preview, where it is the document's own component that does not.
    fn instance_reads(
        &mut self,
        body: &[Stmt],
        pending: &[Def],
        here: &BTreeSet<String>,
        vals: &Vals,
        scope: &Scope,
        withheld: &mut Withheld,
    ) -> Vec<Def> {
        let calls: BTreeMap<&str, &crate::syntax::Instance> = body.iter()
            .filter_map(|st| match &st.kind {
                StmtKind::Instance(i) if !i.name.text.starts_with('#')
                    && !here.contains(&i.name.text) => Some((i.name.text.as_str(), i)),
                _ => None,
            })
            .collect();
        if calls.is_empty() {
            return Vec::new();
        }
        let mut comps: BTreeMap<&str, Option<usize>> = BTreeMap::new();
        let mut out: Vec<Def> = Vec::new();
        let mut defined: BTreeSet<String> = pending.iter().map(|d| d.name.clone()).collect();
        // what the source spells, and what a function called in it reads (#825)
        let prog = self.prog;
        let spelt = body.iter().filter_map(|st| Some((prog.span_text(st.span)?, st.span)))
            .chain(prog.written.plain(scope.module).filter(|_| !scope.closed)
                .map(|n| (n, Span::default())));
        for (text, within) in spelt {
            if !calls.keys().any(|n| text.contains(n)) {
                continue;
            }
            for u in crate::syntax::name_uses(text) {
                let Some(((head, at), rest)) = u.parts.split_first() else { continue };
                let Some((&key, &inst)) = calls.get_key_value(head.as_str()) else { continue };
                let prog = self.prog;
                let Some(k) = *comps.entry(key).or_insert_with(|| {
                    prog.resolve_component(&inst.component.text, scope.module).ok()
                }) else {
                    continue;
                };
                let comp = &prog.components[k];
                let parts: Vec<&str> = rest.iter().map(|(p, _)| p.as_str()).collect();
                let stop = |whole| super::gives::withheld(prog, &self.gives, k, &parts, whole);
                if let Some(stopped) = stop(0) {
                    let name = format!("{head}.{}", parts.join("."));
                    let whole = self.whole(scope, within);
                    let read_whole = stop(parts.len());
                    let own = read_whole.is_none();
                    let why = read_whole.filter(|_| whole).unwrap_or(stopped).says(&name);
                    withheld.read.push((name, why, own));
                    if !(own && whole) {
                        continue;
                    }
                }
                let Some((n, named)) = super::members::offers(prog, comp, &parts, 0) else {
                    continue;
                };
                let member = parts[..n].join(".");
                let name = format!("{head}.{member}");
                if vals.contains_key(&name) || !defined.insert(name.clone()) {
                    continue;
                }
                let last = rest[n - 1].1;
                let span = Span { lo: within.lo + at.lo, hi: within.lo + last.hi };
                let reads = self.call_reads(inst, comp, pending, scope);
                out.push(Def {
                    name,
                    text: String::new(),
                    span,
                    group_ref: false,
                    ty: None,
                    call: Some(Box::new(Call { inst: inst.clone(), member, reads, named })),
                });
            }
        }
        self.handed_reads(body, &calls, pending, vals, scope, &mut defined, &mut out, withheld);
        out
    }

    /// **What is read through an instance handed on as a group** (#1056): `g := G(p)`, whose body
    /// reads `post.top` of the group formal `post`, reads `p.top` of the body writing both calls,
    /// so it is a definition of this body as one written here is (`instance_reads`), said at the
    /// argument where it does not work out.  A number of `g` read from outside waits for those it
    /// reads this way (`Walk::member_reads`).
    #[allow(clippy::too_many_arguments)]
    fn handed_reads(
        &self,
        body: &[Stmt],
        calls: &BTreeMap<&str, &crate::syntax::Instance>,
        pending: &[Def],
        vals: &Vals,
        scope: &Scope,
        defined: &mut BTreeSet<String>,
        out: &mut Vec<Def>,
        withheld: &mut Withheld,
    ) {
        let component = |inst: &crate::syntax::Instance| {
            self.prog.resolve_component(&inst.component.text, scope.module).ok()
        };
        let comp_of = |k: usize| &self.prog.components[k];
        // what each call is handed: the instance's member its body reads, by the formal's path
        let mut through: BTreeMap<&str, BTreeMap<String, String>> = BTreeMap::new();
        for st in body {
            let StmtKind::Instance(taker) = &st.kind else { continue };
            let Some(taker_comp) = component(taker).map(comp_of) else { continue };
            for (place, r) in super::members::handed(taker_comp, taker) {
                let path = crate::syntax::ref_text(r);
                let (head, before) = path.split_once('.').map_or((path.as_str(), None),
                                                                 |(h, t)| (h, Some(t)));
                let Some(&inst) = calls.get(head) else { continue };
                let Some(k) = component(inst) else { continue };
                let comp = comp_of(k);
                for read in self.group_reads(taker_comp, &place, 0) {
                    let full = before.map_or(read.clone(), |b| format!("{b}.{read}"));
                    let parts: Vec<&str> = full.split('.').collect();
                    // (what is handed is read where it is written, and past that by another)
                    let whole = before.filter(|_| self.whole(scope, r.span))
                        .map_or(0, |b| b.split('.').count());
                    if let Some(stop) =
                        super::gives::withheld(self.prog, &self.gives, k, &parts, whole) {
                        let name = format!("{place}.{read}");
                        let why = stop.says(&name);
                        withheld.handed.push((taker.name.text.clone(), name, why));
                        continue;
                    }
                    let Some((n, named)) = super::members::offers(self.prog, comp, &parts, 0)
                    else {
                        continue;
                    };
                    // one a call gives is the instance's to carry, and over what runs
                    // (`lift: r * cos(t)`) it has no one value: no mistake of the argument
                    let named = named
                        || super::members::is_given(self.prog, comp, &parts[..n], 0);
                    let member = parts[..n].join(".");
                    let name = format!("{head}.{member}");
                    if n == parts.len() {
                        through.entry(taker.name.text.as_str()).or_default()
                            .insert(format!("{place}.{read}"), name.clone());
                    }
                    if vals.contains_key(&name) || !defined.insert(name.clone()) {
                        continue;
                    }
                    let reads = self.call_reads(inst, comp, pending, scope);
                    out.push(Def {
                        name,
                        text: String::new(),
                        span: r.span,
                        group_ref: false,
                        ty: None,
                        call: Some(Box::new(Call { inst: inst.clone(), member, reads, named })),
                    });
                }
            }
        }
        for d in out.iter_mut() {
            let Some(call) = d.call.as_mut() else { continue };
            let Some(given) = through.get(call.inst.name.text.as_str()) else { continue };
            let Some(comp) = component(&call.inst).map(comp_of) else { continue };
            call.reads.extend(self.member_reads(comp, &call.member, given.keys()).iter()
                .map(|&k| given[k].clone()));
        }
    }

    /// The definitions of a body an instance's number read from outside waits for: those its
    /// call reads, a group's members with the group's name; and for a component of the file
    /// being worked out, read from where nothing closes it, those its body reads, the file's
    /// constants among them.
    fn call_reads(
        &self,
        inst: &crate::syntax::Instance,
        comp: &Component,
        pending: &[Def],
        scope: &Scope,
    ) -> BTreeSet<String> {
        use super::members::texts;
        let deps = |text: &str| {
            let deps = expr::parse_in(text.trim(), self.units).map(|p| p.body.deps());
            // a number of this file a function called there reads, by its own name
            deps.unwrap_or_default().into_iter().map(|n| match crate::numbers::of_file(&n) {
                Some((file, own)) if file == scope.module => own.to_string(),
                _ => n,
            }).collect::<Vec<String>>()
        };
        let mut given = Vec::new();
        texts(&inst.args, &mut given);
        let mut reads: BTreeSet<String> = given.iter().flat_map(|t| deps(t)).collect();
        if !scope.closed && comp.module == scope.module {
            let defined = super::members::defined(comp);
            let mut body = Vec::new();
            for st in &comp.body {
                if let StmtKind::Instance(i) = &st.kind {
                    texts(&i.args, &mut body);
                }
            }
            body.extend(defined.values().map(|(t, _)| t.clone()));
            // what the body names itself is no constant of its file
            let own: BTreeSet<&str> = comp.formals.iter().map(|f| f.name.text.as_str())
                .chain(defined.keys().map(|k| head(k)))
                .chain(comp.body.iter().filter_map(|st| st.kind.bound_name())
                    .map(|n| n.text.as_str()))
                .collect();
            reads.extend(body.iter().flat_map(|t| deps(t)).filter(|n| !own.contains(head(n))));
        }
        let groups: Vec<String> = reads.iter().map(|n| format!("{n}.")).collect();
        reads.extend(pending.iter().map(|d| &d.name)
            .filter(|n| groups.iter().any(|g| n.starts_with(g.as_str()))).cloned());
        reads
    }

    /// A body's references ordered so a name for a group comes after the name it is for, where
    /// that is another of them (`tiny := smaller` above `smaller := small`): the alias table reads
    /// its aliases in the order they were made.  A cycle keeps its order, and is said elsewhere.
    fn named_first(&self, references: Vec<(String, Ref, bool)>, prefix: &str)
        -> Vec<(String, Ref, bool)> {
        let mut ordered = Vec::with_capacity(references.len());
        let mut left = references;
        while !left.is_empty() {
            let pending: BTreeSet<String> =
                left.iter().map(|(n, _, _)| format!("{prefix}{n}")).collect();
            let waits = |to: &String| pending.iter().any(|p| {
                to == p || to.strip_prefix(p.as_str()).is_some_and(|r| r.starts_with('.'))
            });
            let (ready, rest): (Vec<_>, Vec<_>) = left.into_iter().partition(|(n, _, _)| {
                self.group_aliases.get(&format!("{prefix}{n}")).is_none_or(|to| !waits(to))
            });
            if ready.is_empty() {
                ordered.extend(rest);
                break;
            }
            ordered.extend(ready);
            left = rest;
        }
        ordered
    }

    /// The group of the file a definition's body is written in that `text` names, by the key
    /// the walk holds it under, where nothing nearer does (#594): a body reads its file's
    /// constants, and a group of numbers alone among them is handed on as the file's root hands
    /// it — the file's own (`sizes`, or `{module}.sizes` in a module), a used module's by its
    /// path (`dims.handle_dims`), or one a `use` imports bare.  A formal, or a name the body
    /// declares, hides it; a group carrying geometry is the file's drawing, out of the body's
    /// reach as the drawing is.
    pub(super) fn file_group(&self, text: &str, scope: &Scope) -> Option<String> {
        self.file_group_any(text, scope).filter(|k| !self.carries_geometry(k, 0))
    }

    /// `file_group`, geometry or none.
    pub(super) fn file_group_any(&self, text: &str, scope: &Scope) -> Option<String> {
        if !scope.closed {
            return None;
        }
        let root = head(text);
        if scope.vals.hides(&format!("{root}.")) || self.in_reach(root, scope) {
            return None;
        }
        self.file_keys(text, scope.module).into_iter()
            .find(|k| self.defined_groups.contains(k) || self.group_aliases.contains_key(k))
    }

    /// **The keys the walk may hold `text` under, as `file` reads it at its top**, the nearest
    /// first: the file's own, what a `use` of it imports bare, and a path of a module it `use`s.
    /// The document's names are the keys as written, and are none of a module's (#1902).
    fn file_keys(&self, text: &str, file: Option<usize>) -> Vec<String> {
        let within = |k: usize| format!("{}.{text}", self.prog.modules[k].name);
        let own = file.map_or_else(|| text.to_string(), within);
        let imported = self.prog.imported(head(text), file).map(within);
        let path = Some(text.to_string()).filter(|t| file.is_some() && self.by_path(t, file));
        [Some(own), imported, path].into_iter().flatten().collect()
    }

    /// The scope a definition written in `scope` reads the name `r` in, once every name is known:
    /// at a module's top, the module alone, whatever the document calls so (#1902) — but for a
    /// path of a module it `use`s, which is a key as written.
    pub(super) fn written_in(&self, r: &Ref, scope: &Scope) -> Scope {
        let module = !scope.closed && scope.module.is_some()
            && !self.by_path(&ref_text(r), scope.module);
        Scope { closed: scope.closed || module, whole: self.whole(scope, r.span), ..scope.clone() }
    }

    /// Whether `text` is written by the path of a module `file` `use`s (`big.seal`, `std.front`).
    fn by_path(&self, text: &str, file: Option<usize>) -> bool {
        self.prog.use_stmts(file).iter()
            .any(|u| text.strip_prefix(u.name.as_str()).is_some_and(|t| t.starts_with('.')))
    }

    /// Whether `key` is a group the walk knows, or a name for one.
    pub(super) fn group_known(&self, key: &str) -> bool {
        self.group_names.contains(key) || self.group_aliases.contains_key(key)
    }

    /// Whether the group `key` names geometry, itself or through a group it names.
    pub(super) fn carries_geometry(&self, key: &str, depth: usize) -> bool {
        if depth > MAX_DEPTH {
            return true;
        }
        if let Some(to) = self.group_aliases.get(key) {
            return self.carries_geometry(to, depth + 1);
        }
        let under = format!("{key}.");
        self.aliases.iter().filter(|(a, _, _)| a.starts_with(&under)).any(|(a, _, _)| {
            !self.group_aliases.contains_key(a) || self.carries_geometry(a, depth + 1)
        })
    }

    /// The group `text`, all a definition writes after its `:=` or a member after its label,
    /// names in scope (#594), by the key the walk holds it under — `None` where it names none:
    /// one the body defines or names (`here`), a group formal or a group around the body, one in
    /// force under the scope's prefixes, one a `use` imports bare, or one of a definition's file
    /// (`file_group`), which it is read from wherever it stands (the `bool`).
    fn group_named(
        &self,
        text: &str,
        here: &BTreeSet<String>,
        vals: &Vals,
        scope: &Scope,
    ) -> Option<(String, bool)> {
        let prefix = scope.prefix();
        if here.contains(head(text)) {
            return here.contains(text).then(|| (format!("{prefix}{text}"), false));
        }
        if scope.groups.contains(text) {
            return Some((format!("{prefix}{text}"), false));
        }
        // a number by the name, or a name the body itself makes, hides a group further out (#1865)
        if vals.contains_key(text) {
            return None;
        }
        if vals.binds_here(&format!("{text}.")) {
            return Some(format!("{prefix}{text}")).filter(|k| self.group_known(k))
                .map(|k| (k, false));
        }
        let mut scoped = scope.prefixes.iter().map(|p| format!("{p}{text}"));
        if let Some(k) = scoped.find(|k| self.group_known(k)) {
            return Some((k, false));
        }
        if scope.closed {
            return self.file_group(text, scope).map(|k| (k, true));
        }
        // a module's is read by its key, no name of the document's (#1902)
        self.file_keys(text, scope.module).into_iter().find(|k| self.group_known(k))
            .map(|k| (k, scope.module.is_some()))
    }

    /// A name for a group (`abs`), written as `written`, an alias of the group `group_named`
    /// found: the reference it is an alias by — the file's group by its key, read from anywhere
    /// (the `bool`), or as written — recorded in `group_aliases`.
    fn alias_group(&mut self, abs: String, written: Ref, (to, file): (String, bool))
        -> (Ref, bool) {
        let r = if file { Ref::dotted(&to, written.span) } else { written };
        self.group_aliases.insert(abs, to);
        (r, file)
    }

    /// The definitions of a body to work out: every `param` (an unknown declared as it is met)
    /// and every group's members, each name once; the members naming geometry, which bind as
    /// aliases where no number answers; and the names defined here.
    #[allow(clippy::type_complexity)]
    fn definitions(
        &mut self,
        body: &[Stmt],
        vals: &mut Vals,
        scope: &Scope,
        prefix: &str,
    ) -> (Vec<Def>, Vec<(String, Ref, bool)>, BTreeSet<String>) {
        let mut pending: Vec<Def> = Vec::new();
        let mut references = Vec::new();
        let mut here: BTreeSet<String> = BTreeSet::new();
        // **a group is a value** (#594): `small := sizes` names the group `sizes` names, an alias
        // whose members are read through either name — found among the body's groups, its own
        // in place, and the definitions found so far to name one, `a := b` before `b := sizes`
        let mut groups: BTreeSet<String> = BTreeSet::new();
        for st in body {
            let StmtKind::Group(g) = &st.kind else { continue };
            let members = group_members(g);
            groups.insert(g.name.text.clone());
            groups.extend(members.iter()
                .filter(|(_, _, f)| matches!(f.value, crate::syntax::InstVal::Group(_)))
                .map(|(name, _, _)| name.clone()));
        }
        let mut aliased: BTreeMap<&str, (String, bool)> = BTreeMap::new();
        loop {
            let found: Vec<(&str, (String, bool))> = body.iter().filter_map(|st| match &st.kind {
                StmtKind::Param(pd) if pd.input.is_none() && is_reference(&pd.text)
                    && !aliased.contains_key(pd.name.text.as_str()) => {
                    let group = self.group_named(pd.text.trim(), &groups, vals, scope)?;
                    Some((pd.name.text.as_str(), group))
                }
                _ => None,
            }).collect();
            if found.is_empty() { break; }
            for (name, group) in found {
                aliased.insert(name, group);
                groups.insert(name.to_string());
            }
        }
        for st in body {
            if let StmtKind::Group(g) = &st.kind {
                let abs = format!("{prefix}{}", g.name.text);
                if !self.group_names.insert(abs.clone()) {
                    self.err(Code::E001, g.name.span, format!("`{}` is declared twice", g.name.text));
                }
                self.defined_groups.insert(abs.clone());
                self.names.insert(abs);
                // a group written in place is the outer one's members under its own name, and
                // a group in its own right: `dims.cyl` may be handed on as `dims` may
                let members = group_members(g);
                for (name, label, field) in members {
                    if !here.insert(name.clone()) {
                        self.err(Code::E001, label.span, format!("`{name}` is declared twice"));
                        continue;
                    }
                    let text = match &field.value {
                        crate::syntax::InstVal::Ref(r) => {
                            let text = ref_text(r);
                            let abs = format!("{prefix}{name}");
                            let (r, file) = match self.group_named(&text, &groups, vals, scope) {
                                Some(group) => self.alias_group(abs, r.clone(), group),
                                None => (r.clone(), false),
                            };
                            references.push((name.clone(), r, file));
                            text
                        }
                        crate::syntax::InstVal::Expr(t) => t.clone(),
                        crate::syntax::InstVal::Hint(..) => {
                            let m = "a `hint(…)` leaves a call's formal unbound and seeds it; \
                                     a group's member is a value";
                            self.err(Code::E103, field.span, m);
                            continue;
                        }
                        crate::syntax::InstVal::Group(_) => {
                            let abs = format!("{prefix}{name}");
                            self.group_names.insert(abs.clone());
                            self.defined_groups.insert(abs.clone());
                            self.names.insert(abs);
                            continue;
                        }
                    };
                    let group_ref = matches!(field.value, crate::syntax::InstVal::Ref(_));
                    pending.push(Def { name, text, span: field.span, group_ref, ty: None,
                        call: None });
                }
                continue;
            }
            let StmtKind::Param(pd) = &st.kind else { continue };
            if !here.insert(pd.name.text.clone()) {
                self.err(Code::E001, pd.name.span, format!("`{}` is declared twice", pd.name.text));
                continue;
            }
            // a parameter axis is no definition to work out: its interval is read once they are
            if pd.over().is_some() {
                continue;
            }
            // a name for a group: its members named under it, as a member naming a group's are,
            // and the name an alias of the group
            if let Some(group) = aliased.get(pd.name.text.as_str()) {
                let text = pd.text.trim();
                let abs = format!("{prefix}{}", pd.name.text);
                let (r, file) = self.alias_group(abs, Ref::dotted(text, pd.span), group.clone());
                references.push((pd.name.text.clone(), r, file));
                pending.push(Def {
                    name: pd.name.text.clone(),
                    text: text.to_string(),
                    span: pd.span,
                    group_ref: true,
                    ty: None,
                    call: None,
                });
                continue;
            }
            let ty = pd.input.as_ref().and_then(|i| i.ty);
            if let Some(input) = pd.input.as_ref().filter(|_| !pd.bound()) {
                self.unknown(pd, input, vals, scope);
                continue;
            }
            if let Some((_, span)) = pd.input.as_ref().and_then(|i| i.seed.as_ref()) {
                let m = format!("`{}` is stated; a seed is for an unknown, `param {}: Angle`",
                    pd.name.text, pd.name.text);
                self.err(Code::E040, *span, m);
            }
            pending.push(Def {
                name: pd.name.text.clone(),
                text: pd.text.clone(),
                span: pd.span,
                group_ref: false,
                ty,
                call: None,
            });
        }
        (pending, references, here)
    }

    /// Each group reference's members, named under the definition referring to it; `false`
    /// where the nesting is cyclic, too deep or too large, said at the definition.
    fn nested_members(
        &mut self,
        pending: &mut Vec<Def>,
        vals: &Vals,
        here: &mut BTreeSet<String>,
    ) -> bool {
        // A nested group exposes the selected group's numeric members, including forward
        // references. Keep ordinary dependency ordering for those members too.
        // Each round reads what the last made and no more: the references made then under every
        // name there is, and the names made then under every reference (#1971).
        let mut names: BTreeSet<String> = pending.iter().map(|d| d.name.clone()).collect();
        let mut to: BTreeMap<String, Vec<usize>> = BTreeMap::new();
        let mut read = 0;
        for depth in 0..MAX_DEPTH {
            // (which reference, and what the group it names holds)
            let mut found: BTreeSet<(usize, String)> = BTreeSet::new();
            for d in &pending[read..] {
                for (at, _) in d.name.match_indices('.').filter(|_| read > 0) {
                    found.extend(to.get(&d.name[..at]).into_iter().flatten()
                        .map(|&i| (i, d.name.clone())));
                }
            }
            for (i, d) in pending.iter().enumerate().skip(read).filter(|(_, d)| d.group_ref) {
                let start = format!("{}.", d.text);
                // what the group named holds: numbers in force, or defined beside it — read
                // under its name, never by walking every number in force (#405)
                let defined = names.range(start.clone()..).take_while(|n| n.starts_with(&start));
                found.extend(vals.under(&start).into_keys().chain(defined.cloned())
                    .map(|key| (i, key)));
                to.entry(d.text.clone()).or_default().push(i);
            }
            read = pending.len();
            let mut extra = Vec::new();
            for (i, key) in found {
                let d = &pending[i];
                let name = format!("{}{}", d.name, &key[d.text.len()..]);
                if here.insert(name.clone()) {
                    if depth + 1 == MAX_DEPTH || name.split('.').count() > MAX_DEPTH {
                        self.err(Code::E041, d.span, format!("groups are more than \
                            {MAX_DEPTH} deep here, each named by the next, or one is made of \
                            itself"));
                        return false;
                    }
                    if pending.len() + extra.len() >= MAX_FLAT {
                        self.err(Code::E103, d.span, format!("the groups here come to more than \
                            {MAX_FLAT} names, each with what those in it hold"));
                        return false;
                    }
                    extra.push(Def { name, text: key, span: d.span, group_ref: true,
                        ty: None, call: None });
                }
            }
            if extra.is_empty() { break; }
            names.extend(extra.iter().map(|d| d.name.clone()));
            pending.extend(extra);
        }
        true
    }

    /// The definitions worked out into `vals`, earliest first among those whose reads are
    /// ready; `false` where some are defined in terms of themselves, said at each.
    fn work_out(
        &mut self,
        pending: &[Def],
        vals: &mut Vals,
        scope: &Scope,
        prefix: &str,
        running: &BTreeSet<String>,
    ) -> bool {
        // the names each definition reads; a text that does not parse reads nothing, and is
        // worked out at once so the parse error is the one reported
        let reads: Vec<BTreeSet<String>> = pending
            .iter()
            .map(|d| match &d.call {
                Some(c) => c.reads.clone(),
                // (a list's item, `places.0`, is a name and no text of a number, #1902)
                None if d.group_ref => BTreeSet::from([d.text.clone()]),
                // (a name alone where a condition is asked is read all the same, #1855)
                None => expr::parse_named_in(d.text.trim(), self.units, &|_| true)
                    .map(|p| p.body.deps()).unwrap_or_default(),
            })
            .collect();
        let mut waiting: Vec<usize> = (0..pending.len()).collect();
        loop {
            if waiting.is_empty() { break; }
            let names: BTreeSet<&str> = waiting.iter().map(|&i| pending[i].name.as_str()).collect();
            let (ready, rest): (Vec<usize>, Vec<usize>) = waiting
                .iter()
                .partition(|&&i| !reads[i].iter().any(|n| names.contains(n.as_str())));
            if ready.is_empty() {
                for i in rest {
                    let d = &pending[i];
                    let through = reads[i]
                        .iter()
                        .find(|n| names.contains(n.as_str()) && **n != d.name)
                        .map(|n| format!(", through `{n}`"))
                        .unwrap_or_default();
                    self.err(
                        Code::E041,
                        d.span,
                        format!("`{}` is defined in terms of itself{through}", d.name),
                    );
                    self.unworked(vals, prefix, d.name.clone());
                }
                return false;
            }
            for i in ready {
                let d = &pending[i];
                // the cause is already reported, at the definition it reads — but not what its own
                // text gets wrong beside it (`if(hit and k, 1, 2)` of a number `k`, #1855)
                if reads[i].iter().any(|n| vals.failed(n)) && (d.call.is_some() || d.group_ref
                    || parsed(d.text.trim(), &*vals, self.units).map_or_else(|e| is_unworked(&e),
                                                                            |_| true)) {
                    self.unworked(vals, prefix, d.name.clone());
                    continue;
                }
                if let Some(c) = &d.call {
                    // of a call not made, which is said there (#317)
                    if self.is_void(&c.inst, prefix) {
                        vals.fail(d.name.clone());
                        continue;
                    }
                    match self.instance_value(&c.inst, &c.member, vals, scope) {
                        Ok(a) => vals.insert(d.name.clone(), a),
                        // a curve's compile reads what it can — a number the call gives as a
                        // text over what runs is that text — and its readers say the rest
                        Err(_) if self.sym.is_some() => self.keep_call(&c.inst, vals, scope),
                        Err(_) if c.named => {}
                        Err(e) => {
                            let (inst, comp) = (&c.inst.name.text, &c.inst.component.text);
                            self.err(Code::E103, d.span, format!(
                                "`{}` is read from outside `{inst}`, and `{comp}`'s `{}` is not \
                                 worked out from what the call gives it: {e}",
                                d.name, c.member));
                            self.unworked(vals, prefix, d.name.clone());
                        }
                    }
                    continue;
                }
                // a declared type is what the value is, as a formal's is: `param w: Length := 60`
                // is a length however the 60 was written, and `param w: Length := 60deg` is wrong
                let named = vals.get(&d.text).filter(|_| d.group_ref).cloned();
                let worked = named.map_or_else(
                    || value_minted(&d.text, vals, self.units, &format!("{prefix}{}", d.name)), Ok);
                let worked = worked.and_then(|a| match d.ty {
                    Some(ty) => typed(a, ty, &d.name),
                    None => Ok(a),
                });
                // (a number there for the preview to read is none to a definition beside it, §8.3)
                let whole = self.whole(scope, d.span);
                let kept = reads[i].iter().find_map(|n| vals.withheld(n, whole));
                let worked = kept.map_or(worked, |why| Err(why.clone()));
                match worked {
                    Ok(a) => {
                        self.limited(&a);
                        vals.insert(d.name.clone(), a);
                    }
                    // References to geometry and groups bind as aliases, not numeric values.
                    Err(_) if d.group_ref => {}
                    // a text a curve's variables leave no value to — kept, in the symbolic
                    // mode; a mistake, on the sheet
                    Err(e) => {
                        // a value is worked out once, and a parameter runs: a relation reads it
                        let e = match reads[i].iter().find(|n| running.contains(*n)) {
                            Some(n) => format!("`{n}` runs over an interval, and a value is worked \
                                out once: a relation reads it, and holds for every value of it"),
                            None => e,
                        };
                        let abs = format!("{prefix}{}", d.name);
                        let (text, name, span) = (d.text.clone(), d.name.clone(), d.span);
                        self.turned_in_curve(&abs, &text, span, scope);
                        if !self.keep_text(abs, &text, span, vals, scope) {
                            // a name nothing answers is what is wrong, not the arithmetic it
                            // came to as a plain number of no dimension (#824)
                            let (code, e) = self.unanswered(d, &reads[i], pending, vals, scope)
                                .unwrap_or((Code::E103, e));
                            let said = Diag::new(code, span, None, format!("`{name}`: {e}"));
                            // an axis or a line turned round, and the name it is given (#1897)
                            let abs = format!("{prefix}{name}");
                            let named = code != Code::E101;
                            if named && self.turned_name(abs, &text, scope, said.clone()) {
                                continue;
                            }
                            // one written as a name alone may be a name for what is drawn, which
                            // only every name known can tell (`names_as_values`)
                            let alone = reference(&text, span)
                                .or_else(|| super::opposites::signed(&text, span));
                            if let Some(r) = alone {
                                let at = self.written_in(&r, scope);
                                self.checks.named.push((name.clone(), r, at, said));
                            } else {
                                self.diagnostic(said);
                            }
                            self.unworked(vals, prefix, name);
                        }
                    }
                }
            }
            waiting = rest;
        }
        true
    }

    /// `name`, a definition written under `prefix`, did not work out: a text reading it is refused
    /// without a word more (`Table::failed`), and so is a statement naming it (`check_aliases`).
    fn unworked(&mut self, vals: &mut Vals, prefix: &str, name: String) {
        self.checks.unworked.insert(format!("{prefix}{name}"));
        vals.fail(name);
    }

    /// Why a definition that did not work out did not, where the cause is a name it reads that
    /// nothing answers (#824) — nothing in scope (`unanswered_here`), no definition beside it,
    /// and nothing declared or drawn by that name anywhere in the program — E101 naming it, with
    /// the names in scope nearest its spelling.  `None` where every name it reads is something,
    /// and what `value_read` said is the mistake.  A dotted name is judged by its head (`shield`
    /// of `shield.top`): a member an instance or a group lacks is said by what reads the instance.
    fn unanswered(
        &self,
        def: &Def,
        reads: &BTreeSet<String>,
        pending: &[Def],
        vals: &Vals,
        scope: &Scope,
    ) -> Option<(Code, String)> {
        // what an instance's component does not give (§8.3) is there, and no number of this body's
        let whole = self.whole(scope, def.span);
        if let Some(why) = reads.iter().find_map(|n| vals.withheld(n, whole)) {
            return Some((Code::E101, why.clone()));
        }
        let defined = |root: &str| pending.iter().any(|d| head(&d.name) == root);
        let missing = reads.iter().filter(|n| self.unanswered_here(n, vals, scope)).find(|n| {
            let root = head(n);
            !defined(root) && !vals.has_under(&format!("{root}."))
                && !self.held.names.contains_key(n.as_str()) && !self.in_reach(root, scope)
        })?;
        let root = head(missing);
        if self.declared_anywhere().contains(root) {
            return None;
        }
        let mut m = format!("no such entity: `{root}`");
        if root != missing {
            m.push_str(&format!(" (read as `{missing}`)"));
        }
        let mut among = self.names_in_scope(pending, vals, scope);
        among.remove(&def.name);
        let near: Vec<String> = nearest(root, among).iter().map(|k| format!("`{k}`")).collect();
        if !near.is_empty() {
            m.push_str(&format!("; nearest in scope: {}", near.join(", ")));
        }
        Some((Code::E101, m))
    }

    /// Whether `root` names a group around the body, or something drawn or a group in force
    /// under one of the scope's prefixes.
    fn in_reach(&self, root: &str, scope: &Scope) -> bool {
        scope.groups.contains(root) || scope.prefixes.iter().any(|p| {
            let k = format!("{p}{root}");
            self.names.contains(&k) || self.group_known(&k)
        })
    }

    /// Every name the program declares anywhere, as written: what each statement binds, each
    /// relation's label, each component and its formals, relation word and interface, each module
    /// and each name a `use` imports.  A name among them is something, wherever it stands, and is
    /// never said to be nothing (`unanswered`).
    fn declared_anywhere(&self) -> BTreeSet<String> {
        let p = self.prog;
        let stmts = p.stmts().flat_map(|st| {
            let label = match &st.kind {
                StmtKind::Relation(r) => r.name.as_ref(),
                _ => None,
            };
            st.kind.bound_name().into_iter().chain(label)
        });
        let components = p.components.iter()
            .flat_map(|c| c.name.iter().chain(c.formals.iter().map(|f| &f.name)));
        let words = p.words.iter().map(|d| &d.word).chain(p.interfaces.iter().map(|f| &f.name));
        let uses = p.uses.iter().chain(p.modules.iter().flat_map(|m| &m.uses));
        let imported = uses.clone().flat_map(|u| &u.names);
        let paths = p.modules.iter().map(|m| m.name.as_str()).chain(uses.map(|u| u.name.as_str()))
            .flat_map(|path| path.split('.'));
        stmts.chain(components).chain(words).chain(imported).map(|n| n.text.as_str())
            .chain(paths).map(str::to_string).collect()
    }

    /// The bare names a definition here could have meant: the numbers in force, the body's own
    /// definitions, and what is drawn under the scope's prefix.
    fn names_in_scope(&self, pending: &[Def], vals: &Vals, scope: &Scope) -> BTreeSet<String> {
        let prefix = scope.prefix();
        let from = (std::ops::Bound::Included(prefix), std::ops::Bound::Unbounded);
        let drawn = self.names.range::<str, _>(from).take_while(|k| k.starts_with(prefix))
            .map(|k| &k[prefix.len()..]);
        vals.names().map(String::as_str)
            .chain(pending.iter().map(|d| d.name.as_str()))
            .chain(drawn)
            .map(head)
            .filter(|k| crate::syntax::is_name(k))
            .map(str::to_string)
            .collect()
    }

    /// Each definition worked out to a number, recorded under its absolute name for a reader to
    /// ask for (#596, `Expansion::values`): the drawing's, never a curve's compile over its
    /// variables, nor a hidden copy's (`#3.0.w`).
    fn named_values(&mut self, pending: &[Def], vals: &Vals, prefix: &str) {
        if self.sym.is_some() {
            return;
        }
        // an instance's number read from outside it is recorded where its body is walked
        for d in pending.iter().filter(|d| d.call.is_none()) {
            let abs = format!("{prefix}{}", d.name);
            let Some(a) = vals.get(&d.name) else { continue };
            let Some(value) = a.stated().filter(|v| v.is_finite() && !abs.contains('#')) else {
                continue;
            };
            self.values.entry(abs).or_insert(super::Valued { value, dim: a.dim });
        }
    }

    /// **A claim over measurements in a swept claim's body** (#74), `claim every t: { distance(toe,
    /// ground) <= 2mm }`: recorded as a lone one is, and judged at every sample of the sweep the
    /// elaborator gives it — its place in `Expansion::measured_claims`, which the sweep is kept
    /// by.  `None` where it was refused, or recorded by an earlier walk of the body (§6.21).
    pub(super) fn swept_measurement(
        &mut self,
        c: &crate::syntax::ValueClaim,
        vals: &Vals,
        scope: &Scope,
    ) -> Option<u32> {
        let prefix = scope.prefix().to_string();
        if self.sym.is_some() || !self.claims_judged.insert((c.span, prefix.clone())) {
            return None;
        }
        if c.over_faces() {
            self.err(Code::E103, c.span, "a claim over a set of faces is judged once, where the \
                drawing solves; it stands outside a swept claim".to_string());
            return None;
        }
        let cond = match condition_in(&c.text, vals, self.units, false) {
            Ok(cond) => cond,
            Err(e) => {
                self.err(Code::E103, c.span, format!("`{}`: {e}", c.text));
                return None;
            }
        };
        if cond.measures().is_empty() || cond.names_geometry() {
            self.err(Code::E103, c.span, "a claim over values is judged once, before the solve; \
                it stands outside a swept claim".to_string());
            return None;
        }
        let at = self.measured_claims.len();
        self.measurement(c, cond, vals, scope, &prefix);
        (self.measured_claims.len() > at).then_some(at as u32)
    }

    /// The claim over measurements `c` recorded, its numbers worked out where it stands, or what
    /// is wrong with them said there.
    fn measurement(&mut self, c: &crate::syntax::ValueClaim, cond: expr::Cond, vals: &Vals,
                   scope: &Scope, prefix: &str) {
        match measured(&c.text, &cond, vals, scope) {
            Ok(env) => self.measured_claims.push(super::MeasuredClaim {
                text: c.text.clone(),
                span: c.span,
                prefix: prefix.to_string(),
                prefixes: scope.prefixes.iter().rev().cloned().collect(),
                cond,
                env,
                over: None,
            }),
            Err((code, m)) => self.err(code, c.span, m),
        }
    }

    /// **A claim over values** (#596), `claim torque >= 2Nm`: decided over the numbers in scope
    /// and recorded with each it reads (`Expansion::value_claims`), or what keeps it from being
    /// decided said where it stands.  Judged once where a body is walked again (§6.21).
    pub(super) fn value_claim(
        &mut self,
        c: &crate::syntax::ValueClaim,
        stmt: crate::syntax::StmtId,
        vals: &Vals,
        scope: &Scope,
        prefix: &str,
    ) {
        if self.sym.is_some() || !self.claims_judged.insert((c.span, prefix.to_string())) {
            return;
        }
        let said = |e: String| format!("`{}`: {e}", c.text);
        // one over a set of faces (#993), asked once the sets are made
        if c.over_faces() {
            if let Err(e) = condition_in(&c.text, vals, self.units, true) {
                return self.err(Code::E103, c.span, said(e));
            }
            let scope = Scope { vals: std::rc::Rc::new(vals.clone()), ..scope.clone() };
            let (text, span, at) = (c.text.clone(), c.span, self.faces.at);
            self.aside.claims.push(super::queries::Claim { text, span, stmt, scope, at });
            return;
        }
        let cond = match condition_in(&c.text, vals, self.units, false) {
            Ok(cond) => cond,
            Err(e) => return self.err(Code::E103, c.span, said(e)),
        };
        // a claim over measurements is judged after the solve (#940): its numbers worked out
        // here, its measurements read where the solve puts the geometry
        if !cond.measures().is_empty() && !cond.names_geometry() {
            self.measurement(c, cond, vals, scope, prefix);
            return;
        }
        match claimed(&c.text, &cond, vals, scope) {
            Ok((drawn, within, reads)) => {
                let (within, limits) = within.unzip();
                let limits = limits.unwrap_or_default();
                let reads = reads.into_iter().map(|(name, v)| (format!("{prefix}{name}"), v));
                self.value_claims.push(super::ValueClaimed {
                    text: c.text.clone(),
                    span: c.span,
                    holds: within.as_ref().map_or(drawn, |v| v.holds()),
                    drawn,
                    limits,
                    within,
                    reads: reads.collect(),
                });
            }
            Err((code, m)) => self.err(code, c.span, m),
        }
    }

    /// **A parameter axis** (#391 S1, `param t: Angle over (a, b)`): its interval worked out
    /// over the numbers in scope — two numbers of the declared type, the first below the second
    /// — and recorded once (`Expansion::parameters`) under its absolute name: the document's `t`,
    /// or `hull.v` where the body of the instance `hull` declares it, one for each instance.
    fn parameter_axis(
        &mut self,
        pd: &crate::syntax::ParamDecl,
        over: &crate::syntax::Over,
        vals: &mut Vals,
        scope: &Scope,
    ) {
        let name = &pd.name.text;
        // a file's own is run by no drawing; and a body traced is drawn nowhere, its formal the
        // number that runs
        if self.sym.is_some() || scope.module.is_some() && scope.prefix().is_empty() {
            let m = format!("`{name}` runs over an interval: a parameter belongs to the document \
                             that draws it, or to a component it draws");
            self.err(Code::E040, pd.name.span, m);
            return;
        }
        // the parser said what is wrong with a type that is no number
        let Some(ty @ (Ty::Length | Ty::Angle | Ty::Scalar)) = pd.input.as_ref().and_then(|i| i.ty)
        else {
            return;
        };
        let end = |(text, span): &(String, Span)| -> Result<f64, (Span, String)> {
            let said = |e: String| (*span, format!("`{}`: {e}", text.trim()));
            let a = value_aff(text, vals, self.units).and_then(|a| typed(a, ty, name))
                .map_err(said)?;
            match a.number() {
                Some(v) if v.is_finite() => Ok(v),
                Some(_) => Err(said("an end of a parameter's interval is finite".into())),
                None if a.varies().is_some() => Err(said("an end of a parameter's interval is one \
                                                          number, and this has limits".into())),
                None => Err(said("an end of a parameter's interval is a number, and this reads \
                                  an unknown of the drawing".into())),
            }
        };
        let (from, to) = match (end(&over.from), end(&over.to)) {
            (Ok(a), Ok(b)) => (a, b),
            (Err((span, m)), _) | (_, Err((span, m))) => {
                self.err(Code::E103, span, m);
                return;
            }
        };
        if from >= to {
            let m = format!("`{name}` runs over an increasing interval: from `{}` to `{}`",
                over.from.0.trim(), over.to.0.trim());
            self.err(Code::E103, over.span, m);
            return;
        }
        let abs = format!("{}{name}", scope.prefix());
        self.parameters.insert(abs.clone(), crate::model::Running::new(abs.clone(), ty.dim(),
                                                                       from, to));
        // a relation reading it holds for every value of it (#391 S4): it is read as a number
        // held where the drawing stands, its interval's start, as a face family's station reads
        // its running number — never an unknown, and never a value's
        vals.insert(name.clone(), free(abs.clone(), ty));
        self.held.names.insert(abs, (ty.dim(), from));
    }

    /// `steel := material(E: 200GPa, nu: 0.3)` (#510 P3): a group whose members, worked out as
    /// any group's are, are a material's properties — each one a material has, of its dimension
    /// and in its range (`model::Property::read`), never an unknown of the drawing — stated under
    /// its absolute name, or refused there with what is wrong said where it is written.
    fn material(&mut self, g: &crate::syntax::GroupDecl, vals: &Vals, prefix: &str) {
        use crate::model::{Criterion, Material, Property, FAILS};
        let abs = format!("{prefix}{}", g.name.text);
        if self.materials.contains_key(&abs) {
            return; // a body walked again (§6.21) declares nothing twice
        }
        // each field states one property or is said to be wrong, so every one stated is all
        let mut props = std::collections::BTreeMap::new();
        let mut fails = None;
        for f in &g.fields {
            let Some(label) = &f.label else { continue }; // the parser said
            if label.text == FAILS {
                if fails.is_some() {
                    self.err(Code::E001, label.span, format!("`{FAILS}` is given twice"));
                    continue;
                }
                let read = match &f.value {
                    crate::syntax::InstVal::Ref(r) => Criterion::named(&ref_text(r)),
                    crate::syntax::InstVal::Expr(t) => Criterion::named(&expr::bare(t)),
                    _ => Err(format!("`{FAILS}` is one word, `{}`", Criterion::Tresca.word())),
                };
                match read {
                    Ok(c) => fails = Some(c),
                    Err(m) => self.err(Code::E103, f.span, m),
                }
                continue;
            }
            let p = match Property::named(&label.text) {
                Ok(p) => p,
                Err(m) => { self.err(Code::E103, label.span, m); continue; }
            };
            if props.contains_key(&p) {
                self.err(Code::E001, label.span, format!("`{}` is given twice", label.text));
                continue;
            }
            if matches!(f.value, crate::syntax::InstVal::Group(_)) {
                let m = format!("`{}` is a number, and a material's property is no group",
                                p.name());
                self.err(Code::E103, f.span, m);
                continue;
            }
            // a member that did not work out was said where it did not
            let Some(a) = vals.get(&format!("{}.{}", g.name.text, label.text)) else { continue };
            let limits = a.varies().map(|v| expr::limits::one_number(v, p.name()));
            let read = a.number()
                .ok_or_else(|| limits.unwrap_or_else(|| format!("`{}` is a number the drawing is made \
                                        of, and this reads an unknown of the drawing", p.name())))
                .and_then(|v| p.read(v, a.dim, self.units));
            match read {
                Ok(v) => { props.insert(p, v); }
                Err(m) => self.err(Code::E103, f.span, m),
            }
        }
        let material = if props.len() + fails.iter().len() == g.fields.len() {
            match Material::new(abs.clone(), props) {
                Ok(m) => Some(m.failing(fails.unwrap_or_default())),
                Err(m) => {
                    self.err(Code::E103, g.name.span, m);
                    None
                }
            }
        } else {
            None
        };
        self.materials.insert(abs, material);
    }

    /// `param beta: Angle hint(30deg)` — an input nothing binds: a free value in `vals`, named
    /// as written (the document's root has no prefix), and an entry in `unknowns`.
    fn unknown(
        &mut self,
        pd: &crate::syntax::ParamDecl,
        input: &crate::syntax::Input,
        vals: &mut Vals,
        scope: &Scope,
    ) {
        let name = &pd.name.text;
        if scope.module.is_some() || !scope.prefix().is_empty() {
            let m =
                format!("`{name}` has no value: an unknown belongs to the document that draws it");
            self.err(Code::E040, pd.name.span, m);
            return;
        }
        let ty = match input.ty {
            Some(ty @ (Ty::Length | Ty::Angle | Ty::Scalar)) => ty,
            Some(Ty::Quantity(q)) => {
                self.err(Code::E040, pd.name.span, never_unknown(name, q));
                return;
            }
            Some(_) => {
                let m = format!("`{name}` is an unknown, so a `Length`, an `Angle` or a `Scalar`");
                self.err(Code::E040, pd.name.span, m);
                return;
            }
            None => {
                let m = format!(
                    "`{name}` has no value, so it is an unknown: say what it is, \
                     `param {name}: Length` or `param {name}: Angle`"
                );
                self.err(Code::E040, pd.name.span, m);
                return;
            }
        };
        let seed = input.seed.as_ref().and_then(|(text, span)| {
            match self.seed_number(text, ty, vals) {
                Ok(v) => Some(v),
                Err(e) => {
                    self.err(code_of(&e), *span, format!("`{text}`: {e}"));
                    None
                }
            }
        });
        vals.insert(name.clone(), free(name.clone(), ty));
        self.unknowns.insert(name.clone(), crate::model::Declared { dim: ty.dim(), seed });
    }

    /// A seed for an unknown of type `ty`: a number, of that dimension, in the document's units.
    pub(super) fn seed_number(
        &self,
        text: &str,
        ty: Ty,
        vals: &Vals,
    ) -> Result<f64, String> {
        let a = value_aff(text, vals, self.units)?;
        a.taken(ty.dim(), "a seed")?.stated().ok_or_else(|| "a seed is a number".to_string())
    }
}

/// The names among `among` nearest `name` in spelling — within a third of its length in edits
/// (one at the least), the closest first and at most three — for E101 to offer (#824).
fn nearest(name: &str, among: BTreeSet<String>) -> Vec<String> {
    let reach = (name.chars().count() / 3).max(1);
    let len = name.chars().count();
    let mut near: Vec<(usize, String)> = among.into_iter()
        // a difference in length is that many edits at least
        .filter(|k| k != name && k.chars().count().abs_diff(len) <= reach)
        .map(|k| (edits(name, &k), k))
        .filter(|(d, _)| *d <= reach)
        .collect();
    near.sort();
    near.into_iter().take(3).map(|(_, k)| k).collect()
}

/// How many single-character insertions, deletions, substitutions and swaps of two neighbours
/// turn `a` into `b` (the optimal string alignment distance).
fn edits(a: &str, b: &str) -> usize {
    let (a, b): (Vec<char>, Vec<char>) = (a.chars().collect(), b.chars().collect());
    let w = b.len() + 1;
    let mut d = vec![0usize; (a.len() + 1) * w];
    for i in 0..=a.len() {
        for j in 0..=b.len() {
            d[i * w + j] = if i == 0 || j == 0 {
                i + j
            } else {
                let mut best = (d[(i - 1) * w + j] + 1)
                    .min(d[i * w + j - 1] + 1)
                    .min(d[(i - 1) * w + j - 1] + usize::from(a[i - 1] != b[j - 1]));
                if i > 1 && j > 1 && a[i - 1] == b[j - 2] && a[i - 2] == b[j - 1] {
                    best = best.min(d[(i - 2) * w + j - 2] + 1);
                }
                best
            };
        }
    }
    d[a.len() * w + b.len()]
}

/// E103's words for a parameter axis read where the document's relations are not (#391 S1): a
/// component's body sees none.
pub(super) fn runs_over(name: &str) -> String {
    format!("`{name}` runs over an interval (`param {name}: … over (a, b)`), and only the \
             document's own relations read it")
}

/// E101's words for a name nothing declares.
pub(super) fn undefined(name: &str) -> String {
    if name.contains('.') {
        return format!("`{name}` is not defined: nothing by that name was drawn or declared");
    }
    if expr::builtin(name).is_some() {
        return format!("`{name}` is a built-in function, and a number is what it gives: \
                        `{name}(…)`");
    }
    format!(
        "`{name}` is not defined: a number is `{name} := …`, and an unknown the solve answers for \
         is declared, `param {name}: Length`"
    )
}
