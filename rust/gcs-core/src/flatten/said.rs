//! **A set that says a sweep is read as that sweep** (#737, #744): `solid(S)` is the points inside
//! the set `S`, and where `S`'s body says what a prism's, a drafted prism's or a revolution's
//! says, or what a body occupies under a motion — read off its statements and their trees, never off a word's name or a statement's
//! printed text — the solid is written out as the sweep of the same points (`syntax::Sweep`), so
//! every reader of a solid's text before it is built (a prism's sides for an envelope, a
//! revolution's named side, the carriers a sketch on a face stands on, the gestures that resize
//! it) reads it as it reads one, and the elaborator builds it as one.  The set is a family's
//! instance, its formals bound to what the call gives them (`binding`), or a set written by hand,
//! its names what they name where the solid is (`Bound::Own`): either is read alike.  What the call
//! gives is read where the call stands, and a number the family writes itself where the family
//! does (`Reads`), whatever the solid's own scope calls by the same names.  A set this
//! does not read stays a set, which the elaborator's `solid::defined` may still recognise from its
//! terms.
//!
//! | the body (`p` its point, `F` a face) | written as |
//! |---|---|
//! | `p inside F`, `p distance(>= a, along: n) F`, `p distance(<= b, along: n) F` | `Sweep::Prism { from: a, to: b }` |
//! | the two ordinates, `x := { q \| q outside F }`, `y := { q \| q inside F }`, `distance(p, x) - distance(p, y) >= tan(θ) * distance(p, F)` | `Sweep::Prism { …, draft: θ }` |
//! | `p coincident(under: l, over t in (a, b)) F`, `l` a line | `Sweep::Revolve { axis: l, from: a, to: b }`, unless both ends evaluate and neither is nothing |
//! | `p in T at(under: m) t` for `some t in (a, b)`, `T` a solid — `p inside(under: m, over t in (a, b)) T` | `Sweep::Swept { motion: m, from: a, to: b }`, or `Sweep::Rolled` over no interval |
//! | `p coincident(over s) F`, `F` a face of the drawing, `s` a declared parameter | `Sweep::Swept { motion: None, over: s }` |
//! | `p coincident(over s) I(…).f`, `I(…)` a call written in place | `Sweep::Family` (`family`) |
//! | `p inside F` alone | `Sweep::Through`, naming no body: bounded by every body it is cut from |
use crate::solid::says::{once, Same, Says, Shape};
use crate::syntax::{Arg, Cmp, Component, InstVal, Instance, Measuring, OpArg, Ref, SetLit,
                    Span, StmtKind, Sweep};

/// What a name of the body is bound to: a reference, or a number's text as written.
#[derive(Clone, Debug)]
pub(crate) enum Bound {
    /// A reference, and the kind of entity the formal it is given for is — a face, a line —
    /// which only a formal's type says before the elaborator does.
    Ref(Ref, Option<crate::model::EntKind>),
    /// The name itself, an entity of this kind where the walk knows one: a set written by hand
    /// names the drawing's faces, lines and solids directly.
    Own(Option<crate::model::EntKind>),
    /// A number, as the call writes it, or a formal's default, which reads no name.
    Text(String, Span),
}

/// How a number the set itself writes is read: a family's reads the family's formals and its
/// file's constants, whatever the solid's scope calls by those names.  `None` where it comes to
/// no number there.
pub(crate) type Reads<'a> = &'a dyn Fn(&str, Span) -> Option<Arg>;

/// The reader of a set whose numbers stand where they are read: one that reads no name, or one
/// written by hand, is its text.
pub(crate) fn as_written(text: &str, span: Span) -> Option<Arg> {
    Some(Arg::Dim { text: text.to_string(), span })
}

/// What a set says (`said`): the sweep, what it sweeps — a face, or a motion's solid — and the frame
/// a motion's is seen from.
#[derive(Clone, Debug)]
pub(crate) struct Said {
    pub sweep: Sweep,
    pub of: Ref,
    pub seen_from: Option<Ref>,
}

/// The binding of a set family's formals to an instance's arguments: by label, else by place,
/// else the formal's default.  A member read of what a formal is given (`sketch.ax`) is that
/// member where the call stands, of a kind only the walk there knows.
pub(crate) fn binding<'a>(comp: &'a Component, inst: &'a Instance)
    -> impl Fn(&Ref) -> Option<Bound> + 'a {
    let formals = &comp.formals;
    let positional: Vec<_> = inst.args.iter().filter(|a| a.label.is_none()).collect();
    move |r: &Ref| {
        let name = &r.root.text;
        let k = formals.iter().position(|f| f.name.text == *name)?;
        let given = inst.args.iter().find(|a| a.label.as_ref().is_some_and(|l| l.text == *name))
            .or_else(|| positional.get(k).copied());
        let bare = r.path.is_empty();
        let Some(a) = given else {
            return formals[k].default.clone().filter(|_| bare).map(|(t, s)| Bound::Text(t, s));
        };
        match &a.value {
            InstVal::Ref(given) => {
                let kind = match formals[k].ty {
                    crate::syntax::Ty::Ent(e) if bare => Some(e),
                    _ => None,
                };
                let mut given = given.clone();
                given.path.extend(r.path.iter().cloned());
                Some(Bound::Ref(given, kind))
            }
            InstVal::Expr(t) if bare => Some(Bound::Text(t.clone(), a.span)),
            _ => None,
        }
    }
}

/// What a set's statements come to (`Reader::gather`), a sweep or a part of one: the facts of a
/// face's sweep (`solid::says`, the table `solid::defined` reads the solved terms by), or a body
/// moved.  What a set it is written over says is gathered in with its own.
#[derive(Clone, Debug, Default)]
pub(crate) struct Gathered {
    pub says: Says<Ref, Arg, Turn>,
    moved: Option<Said>,
    /// Ordinates from a point along an axis (`std.origin distance(>= a, along: std.y) p`), which
    /// are along the section's normal where the axis is square to its plane (`Walk::squared`).
    pub across: Vec<Ordinate>,
}

impl Same for Ref {
    fn same(&self, other: &Ref) -> bool {
        crate::syntax::ref_text(self) == crate::syntax::ref_text(other)
    }
}

/// `from distance(…, along: axis) p`: at least `lo`, at most `hi`, or both.
#[derive(Clone, Debug)]
pub(crate) struct Ordinate {
    pub from: Ref,
    pub axis: Ref,
    pub lo: Option<Arg>,
    pub hi: Option<Arg>,
}

/// A face turned about `axis` over an interval, the ends as written: a line's or an axis's turn,
/// or a frame's (`frame`), which is about the line the frame turns about (`Walk::turning`).
#[derive(Clone, Debug)]
pub(crate) struct Turn {
    face: Ref,
    pub axis: Ref,
    pub ends: (Arg, Arg),
    pub frame: bool,
}

impl Gathered {
    /// This and `other`, what each says holding of the point: `None` where the two are no one sweep.
    fn and(mut self, other: Gathered) -> Option<Gathered> {
        self.says = self.says.and(other.says)?;
        if let Some(m) = other.moved {
            once(&mut self.moved, m)?;
        }
        self.across.extend(other.across);
        Some(self)
    }

    /// The same said in the words of a set written over this one: each face, line and solid as
    /// `of` names it there, each number as `number` reads it.
    fn over(self, of: &dyn Fn(Ref) -> Option<Ref>, number: &dyn Fn(Arg) -> Option<Arg>)
        -> Option<Gathered> {
        // what is not said stays so; what is and cannot be named there makes the whole `None`
        fn each<X, Y>(x: Option<X>, f: impl FnOnce(X) -> Option<Y>) -> Option<Option<Y>> {
            match x {
                Some(x) => f(x).map(Some),
                None => Some(None),
            }
        }
        let at = |x: Option<(Ref, Arg)>| each(x, |(f, a)| Some((of(f)?, number(a)?)));
        let Says { inside, lo, hi, lean, turn } = self.says;
        let says = Says {
            inside: each(inside, of)?,
            lo: at(lo)?,
            hi: at(hi)?,
            lean: at(lean)?,
            turn: each(turn, |t| Some(Turn { face: of(t.face)?, axis: of(t.axis)?, frame: t.frame,
                                             ends: (number(t.ends.0)?, number(t.ends.1)?) }))?,
        };
        let moved = each(self.moved, |mut m| {
            m.of = of(m.of)?;
            for r in m.sweep.references_mut().into_iter().chain(m.seen_from.as_mut()) {
                *r = of(r.clone())?;
            }
            for a in m.sweep.args_mut() {
                *a = number(a.clone())?;
            }
            Some(m)
        })?;
        let across = self.across.into_iter().map(|o| {
            Some(Ordinate { from: of(o.from)?, axis: of(o.axis)?, lo: each(o.lo, number)?,
                            hi: each(o.hi, number)? })
        }).collect::<Option<_>>()?;
        Some(Gathered { says, moved, across })
    }

    /// The sweep this is, and what it sweeps — `None` where it is none of the table's.
    pub(crate) fn sweep(self) -> Option<Said> {
        if !self.across.is_empty() {
            return None;
        }
        if let Some(m) = self.moved {
            return self.says.is_nothing().then_some(m);
        }
        let (sweep, of) = match self.says.shape()? {
            // the interval as written: which end is nothing is a number's to say, where the ends
            // are evaluated (`Walk::off_its_face`, `program::solids::build`)
            Shape::Turn(Turn { face, axis, ends: (from, to), frame: false }) => {
                (Sweep::Revolve { axis, from: Some(from), to: Some(to) }, face)
            }
            Shape::Turn(_) => return None,
            // naming no body: the evaluator bounds it by every body it is cut from (`solid::uses`)
            Shape::Through(f) => (Sweep::Through, f),
            // (whether a lean takes the section in is its number's to say, once it has one)
            Shape::Prism { draft: Some(_), sectioned: true, .. } => return None,
            Shape::Prism { face, from, to, draft, .. } => (Sweep::Prism { from, to, draft }, face),
        };
        Some(Said { sweep, of, seen_from: None })
    }
}

/// The other way along the same line, as text.
pub(crate) fn negated(a: Arg) -> Arg {
    match a {
        Arg::Dim { text, span } => Arg::Dim { text: format!("-({text})"), span },
        other => other,
    }
}

/// A reference by the name it is written as.
fn named(r: &Ref) -> String { crate::syntax::ref_text(r) }

/// The most sets one written over another is read through: a family over itself ends here.
pub(crate) const DEEP: usize = 16;

/// What reads a set's statements (`gather`): the program, whose set families its body may call.
#[derive(Clone, Copy)]
pub(crate) struct Reader<'a> {
    pub prog: &'a crate::syntax::Program,
    /// The file the set is written in, whose components its calls name.
    pub module: Option<usize>,
    /// What a set named in the body, and made outside it, says, in the words of the scope the body
    /// stands in: `None` for a name of anything else.
    pub made: &'a dyn Fn(&Ref) -> Option<Gathered>,
}

/// The sweep `lit` says and what it sweeps, its names bound by `bind` (a name no formal is
/// is itself) and each number it writes itself read by `reads` — `None` where it says none of the
/// table's.
pub(crate) fn said(lit: &SetLit, bind: &dyn Fn(&Ref) -> Option<Bound>, reads: Reads, by: Reader)
    -> Option<Said> {
    by.gather(lit, bind, reads, 0)?.sweep()
}

impl Reader<'_> {
    /// What `lit`'s statements say of its point, its names bound by `bind` and each number it
    /// writes itself read by `reads`.
    pub(crate) fn gather(&self, lit: &SetLit, bind: &dyn Fn(&Ref) -> Option<Bound>, reads: Reads,
                         deep: usize) -> Option<Gathered> {
        use crate::model::EntKind;
        if deep > DEEP {
            return None;
        }
        let p = lit.bound.text.as_str();
        // a face a formal of that type is given, or one a set written by hand names: a name the
        // walk knows no kind of (a plane, a solid, a set) is the elaborator's to tell apart
        // (`solid::defined` reads those)
        let typed = |r: &Ref, kinds: &[EntKind]| -> Option<Ref> {
            match bind(r)? {
                Bound::Ref(a, Some(k)) if kinds.contains(&k) => Some(a),
                Bound::Own(Some(k)) if kinds.contains(&k) => Some(r.clone()),
                _ => None,
            }
        };
        let face = |r: &Ref| typed(r, &[EntKind::Face]);
        // the numbers the set names itself (`lo := -t`), which are read as what they are written as
        let own: Vec<(&str, &str)> = lit.body.iter().filter_map(|st| match &st.kind {
            StmtKind::Param(d) if d.bound() && d.input.is_none() => {
                Some((d.name.text.as_str(), d.text.as_str()))
            }
            _ => None,
        }).collect();
        let spelled = |text: &str| -> String {
            let mut text = text.trim().to_string();
            for _ in &own {
                let read = crate::flatten::values::substitute_with(&text, |n| {
                    own.iter().find(|(m, _)| *m == n).map(|(_, t)| format!("({t})"))
                });
                if read == text {
                    break;
                }
                text = read;
            }
            text
        };
        // a number given as a name is that name's text where the call is written; any other is the
        // set's own (`-t`, a constant of its file), read where the set reads it
        let number = |text: &str, span: Span| -> Option<Arg> {
            let text = spelled(text);
            match bind(&Ref::new(&text)) {
                Some(Bound::Text(t, s)) => as_written(&t, s),
                Some(Bound::Ref(r, _)) => as_written(&crate::syntax::ref_text(&r), r.span),
                Some(Bound::Own(_)) | None => {
                    match crate::expr::parse(&text).ok()?.body.deps().is_empty() {
                        true => as_written(&text, span),
                        false => reads(&text, span),
                    }
                }
            }
        };
        let mut all = Gathered::default();
        if let Some(m) = moved(lit, bind, &number) {
            once(&mut all.moved, m)?;
            return Some(all);
        }
        let mut sets: Vec<(String, &SetLit)> = Vec::new();
        let mut lean = None;
        // the calls written in the body that nothing has said the point is in yet
        let mut calls: Vec<&str> = lit.body.iter().filter_map(|st| match &st.kind {
            StmtKind::Instance(i) => Some(i.name.text.as_str()),
            _ => None,
        }).collect();
        for st in &lit.body {
            match &st.kind {
                StmtKind::Relation(r) => {
                    let w = r.form.written()?;
                    let of_p = |o: &Ref| o.root.text == p && o.path.is_empty();
                    let [q, of] = w.ops.as_slice() else { return None };
                    // an ordinate from a point along an axis, `along: n` being the face's own
                    let along = w.args.iter().find_map(|a| match a {
                        OpArg::Named(n, Arg::Ref(r)) if n.text == "along" => Some(r),
                        _ => None,
                    });
                    if let Some(axis) = along.filter(|_| w.word.text == "distance") {
                        let from = match (of_p(q), of_p(of)) {
                            (false, true) => q,
                            (true, false) => of,
                            _ => return None,
                        };
                        if w.args_said() != 3 || w.grow().is_some() {
                            return None;
                        }
                        let ((t, s), (cmp, high)) = (w.dim()?, w.bound()?);
                        let v = number(t, s)?;
                        let (lo, hi) = match (cmp, high) {
                            (Cmp::Ge, None) => (Some(v), None),
                            (Cmp::Le, None) => (None, Some(v)),
                            (Cmp::In, Some((h, s))) => (Some(v), Some(number(h, *s)?)),
                            _ => return None,
                        };
                        // read from the point back to where it is counted from, it is the other way
                        let (lo, hi) = match of_p(of) {
                            true => (lo, hi),
                            false => (hi.map(negated), lo.map(negated)),
                        };
                        let there = |r: &Ref| of_another(bind, r.clone());
                        all.across.push(Ordinate { from: there(from)?, axis: there(axis)?, lo, hi });
                        continue;
                    }
                    if !of_p(q) {
                        return None;
                    }
                    // (in a set as it stands, and not as anything carries it)
                    let within = w.side() == Some((Cmp::Le, None))
                        && !w.args.iter().any(|a| matches!(a, OpArg::Over { .. } | OpArg::Named(..)));
                    let Some(f) = face(of) else {
                        // in another set: what that one says
                        if !within {
                            return None;
                        }
                        let bare = of.path.is_empty();
                        calls.retain(|c| !bare || *c != of.root.text);
                        let of_the_body = lit.body.iter().filter(|_| bare).find_map(|st| {
                            match &st.kind {
                                StmtKind::Set(x) if x.name.text == of.root.text => {
                                    Some(self.gather(&x.lit, bind, reads, deep + 1))
                                }
                                StmtKind::Instance(i) if i.name.text == of.root.text => {
                                    Some(self.called(i, bind, deep + 1).and_then(|g| {
                                        g.over(&|r| of_another(bind, r), &|a| match a {
                                            Arg::Dim { text, span } => number(&text, span),
                                            other => Some(other),
                                        })
                                    }))
                                }
                                _ => None,
                            }
                        });
                        let other = match of_the_body {
                            Some(x) => x?,
                            None => (self.made)(&of_another(bind, of.clone())?)?,
                        };
                        all = all.and(other)?;
                        continue;
                    };
                    // within the face, as written (`p inside F`) or lowered (`p coincident(<=) F`)
                    if within {
                        all.says.within(f)?;
                        continue;
                    }
                    match (w.word.text.as_str(), w.args.as_slice()) {
                        // an ordinate along the face's normal, bounded one way or both
                        ("distance", _) => {
                            let along_n = w.sel("along").as_deref() == Some("n");
                            let (Some((cmp, high)), Some((t, s))) = (w.bound(), w.dim()) else {
                                return None;
                            };
                            if !along_n || w.grow().is_some() || w.args_said() != 3 {
                                return None;
                            }
                            let v = number(t, s)?;
                            match (cmp, high) {
                                (Cmp::Ge, None) => all.says.between(f, Some(v), None)?,
                                (Cmp::Le, None) => all.says.between(f, None, Some(v))?,
                                (Cmp::In, Some((h, s))) => {
                                    all.says.between(f, Some(v), Some(number(h, *s)?))?;
                                }
                                _ => return None,
                            }
                        }
                        ("coincident" | "inside", args) => {
                            let (mut under, mut over) = (None, None);
                            for a in args {
                                match a {
                                    OpArg::Named(n, Arg::Ref(r)) if n.text == "under" => {
                                        under = Some(r.clone());
                                    }
                                    OpArg::Over { ends: Some([a, b]), .. } => {
                                        over = Some((number(&a.0, a.1)?, number(&b.0, b.1)?));
                                    }
                                    _ => return None,
                                }
                            }
                            let under = under?;
                            // the line a revolution turns about, or a frame that turns about one
                            let line = typed(&under, &[EntKind::Line, EntKind::Axis]);
                            let frame = line.is_none();
                            let axis = match line {
                                Some(l) => l,
                                None => typed(&under, &[EntKind::Frame])?,
                            };
                            once(&mut all.says.turn, Turn { face: f, axis, ends: over?, frame })?;
                        }
                        _ => return None,
                    }
                }
                StmtKind::Set(s) => sets.push((s.name.text.clone(), &s.lit)),
                StmtKind::Measured(m) if lean.is_none() => lean = Some(m),
                // read where the statement naming it is, and one none names is no sweep's
                StmtKind::Instance(_) => {}
                StmtKind::Param(d) if d.bound() && d.input.is_none() => {}
                _ => return None,
            }
        }
        if !calls.is_empty() {
            return None;
        }
        if let Some(m) = lean {
            once(&mut all.says.lean, lean_of(m, &sets, p, &face, &number)?)?;
        }
        Some(all)
    }

    /// What a set family's call written in a set's body says, in the words of that body: its
    /// formals what the call gives them, and a number the family works from them the text it comes
    /// to there.  A number over anything else the family's file names is not read here, nor a call
    /// the walk would refuse, which is the walk's to say.
    fn called(&self, inst: &Instance, outer: &dyn Fn(&Ref) -> Option<Bound>, deep: usize)
        -> Option<Gathered> {
        let comp = &self.prog.components[
            self.prog.resolve_component(&inst.component.text, self.module).ok()?];
        if !fits(comp, inst, outer) {
            return None;
        }
        // (one placed in a frame names that frame's datums, not its caller's)
        let placed = inst.membership.path().next().is_some();
        let bind = binding(comp, inst);
        let reads = |text: &str, span: Span| -> Option<Arg> {
            let formal = |n: &str| match bind(&Ref::new(n))? {
                Bound::Text(t, _) => Some(format!("({t})")),
                Bound::Ref(r, _) => Some(format!("({})", named(&r))),
                Bound::Own(_) => None,
            };
            crate::expr::parse(text).ok()?.body.deps().iter().all(|n| formal(n).is_some())
                .then(|| Arg::Dim { text: crate::flatten::values::substitute_with(text, formal), span })
        };
        // (a set the family's own file makes is no call's to read)
        Reader { module: comp.module, made: &|_| None, ..*self }
            .gather(comp.set.as_ref()?, &bind, &reads, deep)
            .filter(|g| !placed || g.across.is_empty())
    }
}

/// Whether `inst` gives `comp` what its formals ask for, as far as this reader knows: each
/// argument a formal's, each formal given once or a default, and each entity of the formal's kind.
fn fits(comp: &Component, inst: &Instance, outer: &dyn Fn(&Ref) -> Option<Bound>) -> bool {
    use crate::syntax::Ty;
    let formals = &comp.formals;
    let mut given: Vec<Option<&InstVal>> = vec![None; formals.len()];
    let mut place = 0;
    for a in &inst.args {
        let k = match &a.label {
            Some(l) => formals.iter().position(|f| f.name.text == l.text),
            None => {
                place += 1;
                Some(place - 1)
            }
        };
        let Some(slot) = k.and_then(|k| given.get_mut(k)) else { return false };
        if slot.replace(&a.value).is_some() {
            return false;
        }
    }
    formals.iter().zip(given).all(|(f, v)| match (f.ty, v) {
        (_, None) => f.default.is_some(),
        (Ty::Ent(e), Some(InstVal::Ref(r))) => {
            matches!(outer(r), Some(Bound::Ref(_, Some(k)) | Bound::Own(Some(k))) if k == e)
        }
        (Ty::Ent(_), Some(_)) => false,
        (_, Some(_)) => true,
    })
}

/// The frames a set turns a face under (`p coincident(under: f, over t in (a, b)) F`), by the
/// names it writes: whatever `under:` names there, a line or an axis among them.
pub(crate) fn turned_under(lit: &SetLit) -> impl Iterator<Item = &Ref> {
    lit.body.iter().filter_map(|st| match &st.kind {
        StmtKind::Relation(r) => r.form.written(),
        _ => None,
    }).filter(|w| {
        w.word.text == "coincident"
            && w.args.iter().any(|a| matches!(a, OpArg::Over { ends: Some(_), .. }))
    }).flat_map(|w| w.args.iter().filter_map(|a| match a {
        OpArg::Named(n, Arg::Ref(r)) if n.text == "under" => Some(r),
        _ => None,
    }))
}

/// The set a set says its point is in, and says nothing else (`{ p | p in w }`).
pub(crate) fn only_in(lit: &SetLit) -> Option<&Ref> {
    let [st] = lit.body.as_slice() else { return None };
    let StmtKind::Relation(r) = &st.kind else { return None };
    let w = r.form.written()?;
    let [p, of] = w.ops.as_slice() else { return None };
    let bare = !w.args.iter().any(|a| matches!(a, OpArg::Over { .. } | OpArg::Named(..)));
    (bare && w.side() == Some((Cmp::Le, None)) && p.root.text == lit.bound.text
        && p.path.is_empty()).then_some(of)
}

/// What a name a call was given is where the call stands: a formal's own, or the name itself — as
/// a standard datum is, which a family names as its caller does.
fn of_another(bind: &dyn Fn(&Ref) -> Option<Bound>, r: Ref) -> Option<Ref> {
    match bind(&r) {
        Some(Bound::Ref(a, _)) => Some(a),
        Some(Bound::Own(_)) => Some(r),
        None if r.root.text == "std" => Some(r),
        _ => None,
    }
}

/// **What a body occupies under a motion** (#744): the set of one statement, `p in T at(under: m) t`
/// for some `t` of an interval, a declared parameter's or the whole roll — read into its relation as
/// `p inside(under: m, over t in (a, b)) T`, `T` a solid.  In place in `solid(…)`,
/// under a name of its own, or as a family's body, it is the same set, and is the same sweep.  Or
/// `p coincident(over s) F`, a face of the drawing as the declared parameter `s` runs (#398 B).
fn moved(lit: &SetLit, bind: &dyn Fn(&Ref) -> Option<Bound>,
         number: &dyn Fn(&str, Span) -> Option<Arg>) -> Option<Said> {
    use crate::model::EntKind;
    use crate::syntax::RunsOver;
    let [st] = lit.body.as_slice() else { return None };
    let StmtKind::Relation(r) = &st.kind else { return None };
    let w = r.form.written()?;
    let [p, tool] = w.ops.as_slice() else { return None };
    // a body under a motion, or a face of the drawing as a declared parameter runs (#398)
    let over_declared = w.args.iter().any(|a| matches!(a, OpArg::Over { ends: None, .. }));
    let reads = match w.word.text.as_str() {
        // (bare, `p in w` is what `w` says, carried by nothing)
        "inside" => !w.args.is_empty(),
        "coincident" => over_declared,
        _ => false,
    };
    if !reads || p.root.text != lit.bound.text || !p.path.is_empty() {
        return None;
    }
    // what a name is, and of what kind where that is known: what the call gives it, with the
    // members read of that, or where the set is written by hand the name itself
    let entity = |r: &Ref| -> Option<(Ref, Option<EntKind>)> {
        match bind(r)? {
            Bound::Ref(a, k) => Some((a, k)),
            Bound::Own(k) => Some((r.clone(), k)),
            Bound::Text(..) => None,
        }
    };
    // a face carried by a motion is a region's (`solid/carried.rs`); a line or a point is the
    // builder's to refuse in its words (`program::solids`), with what is told apart later
    let (of, kind) = entity(tool)?;
    // — one a path names (`part.sec`) is so where it turns about a line, a revolution by hand, and
    // is else the builder's to read or refuse, a face family's (`some s: p in st.sec at s`) too;
    // but over a declared parameter, the path's own number, any face is a family's (#243)
    if w.word.text == "inside" && kind == Some(EntKind::Face) && !over_declared {
        let line = w.args.iter().any(|a| matches!(a, OpArg::Named(n, Arg::Ref(r))
            if n.text == "under" && entity(r).is_some_and(|(_, k)| {
                matches!(k, Some(EntKind::Line | EntKind::Axis))
            })));
        if tool.path.is_empty() || line {
            return None;
        }
    }
    let (mut motion, mut seen_from, mut over) = (None, None, None);
    for a in &w.args {
        let twice = match a {
            OpArg::Named(n, Arg::Ref(r)) if n.text == "under" => motion.replace(entity(r)?.0).is_some(),
            OpArg::Named(n, Arg::Ref(r)) if n.text == "seen_from" => {
                seen_from.replace(entity(r)?.0).is_some()
            }
            OpArg::Over { key, ends } => {
                let ends = match ends {
                    Some([a, b]) => Some((number(&a.0, a.1)?, number(&b.0, b.1)?)),
                    None => None,
                };
                over.replace((key.clone(), ends)).is_some()
            }
            _ => return None,
        };
        if twice {
            return None;
        }
    }
    let sweep = match over {
        // no interval: the whole roll, bounded by the bodies the solid is cut from (#746)
        None => Sweep::Rolled { motion },
        Some((name, ends)) => {
            let declared = ends.is_none();
            // (a declared parameter's ends are its declaration's, `Walk::declared_interval`)
            let end = || Arg::Dim { text: String::new(), span: name.span };
            let (from, to) = ends.unwrap_or_else(|| (end(), end()));
            Sweep::Swept { motion, from, to, over: RunsOver { name, declared } }
        }
    };
    Some(Said { sweep, of, seen_from })
}

/// **A face family** (#744): the set of `p coincident(over s) Station(…).f`, what the face `f` of
/// the station written in place occupies at some value of the declared parameter `s` — its body the
/// call, a statement of its own, and the relation reading it — and whether it says an interval of
/// its own.  Its key is the reader's to give.
pub(crate) fn family(lit: &SetLit) -> Option<(crate::syntax::FamilySpec, bool)> {
    use crate::syntax::Seg;
    let [a, b] = lit.body.as_slice() else { return None };
    // the call and what reads it, whichever is written first (P2)
    let ((StmtKind::Instance(inst), StmtKind::Relation(r))
        | (StmtKind::Relation(r), StmtKind::Instance(inst))) = (&a.kind, &b.kind) else {
        return None;
    };
    let w = r.form.written()?;
    let ([p, of], [OpArg::Over { key, ends }]) = (w.ops.as_slice(), w.args.as_slice()) else {
        return None;
    };
    if w.word.text != "coincident" || p.root.text != lit.bound.text || !p.path.is_empty()
        || of.root.text != inst.name.text {
        return None;
    }
    let (Seg::Field(root), path) = of.path.split_first()? else { return None };
    let spec = crate::syntax::FamilySpec {
        instance: inst.clone(),
        face: Ref { root: root.clone(), path: path.to_vec(), span: of.span },
        swept: key.clone(),
        domain: (String::new(), String::new()),
        held: None,
        legs: Vec::new(),
    };
    Some((spec, ends.is_some()))
}

/// The draft a lean states, `distance(p, x) - distance(p, y) >= tan(θ) * distance(p, F)` over `x
/// := { q | q outside F }` and `y := { q | q inside F }`, read off the bound's tree: `F`, one face
/// throughout, and `θ`, bound.
fn lean_of(m: &crate::syntax::Measured, sets: &[(String, &SetLit)], p: &str,
           face: &dyn Fn(&Ref) -> Option<Ref>, number: &dyn Fn(&str, Span) -> Option<Arg>)
    -> Option<(Ref, Arg)> {
    use crate::expr::Op;
    // the face a set's one statement puts its point within or without
    let side = |lit: &SetLit| -> Option<(Cmp, Ref)> {
        let [st] = lit.body.as_slice() else { return None };
        let w = match &st.kind { StmtKind::Relation(r) => r.form.written()?, _ => return None };
        let of_q = w.ops.first().is_some_and(|o| o.root.text == lit.bound.text && o.path.is_empty());
        match w.side()? {
            (cmp @ (Cmp::Le | Cmp::Ge), None) if of_q => Some((cmp, face(&w.ops[1])?)),
            _ => None,
        }
    };
    let [(a, x), (b, y)] = sets else { return None };
    let ((ca, fa), (cb, fb)) = (side(x)?, side(y)?);
    let (out, into) = match (ca, cb) {
        (Cmp::Ge, Cmp::Le) => (a, b),
        (Cmp::Le, Cmp::Ge) => (b, a),
        _ => return None,
    };
    let Measuring::Bin(Op::Sub, beyond, within) = &m.lhs else { return None };
    if m.cmp != Some(Cmp::Ge) || distance(beyond, p)?.root.text != *out
        || distance(within, p)?.root.text != *into {
        return None;
    }
    // `tan(θ) * distance(p, F)`, either way round
    let Measuring::Bin(Op::Mul, l, r) = &m.rhs else { return None };
    let (text, span, plane) = match (l.as_ref(), r.as_ref()) {
        (Measuring::Number { text, span }, d) | (d, Measuring::Number { text, span }) => {
            (text, *span, distance(d, p)?)
        }
        _ => return None,
    };
    let f = face(plane)?;
    if named(&fa) != named(&f) || named(&fb) != named(&f) {
        return None;
    }
    Some((f, number(&tangent_of(text)?, span)?))
}

/// `distance(p, s)`, `s` named bare: what it is measured to.
fn distance<'m>(t: &'m Measuring, p: &str) -> Option<&'m Ref> {
    use crate::expr::Measure;
    let Measuring::Measure(d) = t else { return None };
    let [from, to] = d.args.as_slice() else { return None };
    let bare = |r: &Ref| r.path.is_empty();
    (d.measure == Measure::Distance && d.at.is_none() && bare(from) && bare(to)
        && from.root.text == p).then_some(to)
}

/// `θ` as written, where `text` is the one call `tan(θ)` — read off the expression's tree, its
/// argument the text within the call's parentheses.
fn tangent_of(text: &str) -> Option<String> {
    let text = &crate::expr::unhomed(text);
    let crate::expr::Ast::Call(name, args) = crate::expr::parse(text).ok()?.body else {
        return None;
    };
    if name != "tan" || args.len() != 1 {
        return None;
    }
    let t = text.trim();
    let inner = t.strip_prefix("tan")?.trim_start().strip_prefix('(')?.strip_suffix(')')?;
    Some(inner.trim().to_string())
}
