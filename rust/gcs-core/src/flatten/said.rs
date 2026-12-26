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
use crate::syntax::{Arg, Cmp, Component, InstVal, Instance, Measuring, OpArg, Ref, SetLit,
                    Span, StmtKind, Sweep, Written};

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
/// else the formal's default.
pub(crate) fn binding<'a>(comp: &'a Component, inst: &'a Instance)
    -> impl Fn(&str) -> Option<Bound> + 'a {
    let formals = &comp.formals;
    let positional: Vec<_> = inst.args.iter().filter(|a| a.label.is_none()).collect();
    move |name: &str| {
        let k = formals.iter().position(|f| f.name.text == name)?;
        let given = inst.args.iter().find(|a| a.label.as_ref().is_some_and(|l| l.text == name))
            .or_else(|| positional.get(k).copied());
        let Some(a) = given else {
            return formals[k].default.clone().map(|(t, s)| Bound::Text(t, s));
        };
        match &a.value {
            InstVal::Ref(r) => {
                let kind = match formals[k].ty {
                    crate::syntax::Ty::Ent(e) => Some(e),
                    _ => None,
                };
                Some(Bound::Ref(r.clone(), kind))
            }
            InstVal::Expr(t) => Some(Bound::Text(t.clone(), a.span)),
            _ => None,
        }
    }
}

/// The sweep `lit` says and what it sweeps, its names bound by `bind` (a name no formal is
/// is itself) and each number it writes itself read by `reads` — `None` where it says none of the
/// table's.
pub(crate) fn said(lit: &SetLit, bind: &dyn Fn(&str) -> Option<Bound>, reads: Reads)
    -> Option<Said> {
    let of_a_face = |(sweep, of)| Said { sweep, of, seen_from: None };
    let p = lit.bound.text.as_str();
    // a face a formal of that type is given, or one a set written by hand names: a name the
    // walk knows no kind of (a plane, a solid, a set) is the elaborator's to tell apart
    // (`solid::defined` reads those)
    use crate::model::EntKind;
    let typed = |r: &Ref, kinds: &[EntKind]| -> Option<Ref> {
        match bind(&r.root.text) {
            Some(Bound::Ref(a, Some(k))) if r.path.is_empty() && kinds.contains(&k) => Some(a),
            Some(Bound::Own(Some(k))) if r.path.is_empty() && kinds.contains(&k) => Some(r.clone()),
            _ => None,
        }
    };
    let face = |r: &Ref| typed(r, &[EntKind::Face]);
    // and a line a revolution turns about
    let line = |r: &Ref| typed(r, &[EntKind::Line, EntKind::Axis]);
    // a number given as a name is that name's text where the call is written; any other is the
    // set's own (`-t`, a constant of its file), read where the set reads it
    let number = |text: &str, span: Span| -> Option<Arg> {
        let text = text.trim();
        match bind(text) {
            Some(Bound::Text(t, s)) => as_written(&t, s),
            Some(Bound::Ref(r, _)) => as_written(&crate::syntax::ref_text(&r), r.span),
            Some(Bound::Own(_)) | None => {
                match crate::expr::parse(text).ok()?.body.deps().is_empty() {
                    true => as_written(text, span),
                    false => reads(text, span),
                }
            }
        }
    };
    if let Some(s) = moved(lit, bind, &number) {
        return Some(s);
    }
    let of_p = |w: &Written| w.ops.first().is_some_and(|o| o.root.text == p && o.path.is_empty());
    let mut inside = None;
    let (mut lo, mut hi) = (None, None);
    let mut sets: Vec<(String, &SetLit)> = Vec::new();
    let mut lean = None;
    let mut turn = None;
    for st in &lit.body {
        match &st.kind {
            StmtKind::Relation(r) => {
                let w = r.form.written()?;
                if !of_p(w) || w.ops.len() != 2 {
                    return None;
                }
                let f = face(&w.ops[1])?;
                // within the face, as written (`p inside F`) or lowered (`p coincident(<=) F`)
                if w.side() == Some((Cmp::Le, None)) {
                    if inside.replace(f).is_some() {
                        return None;
                    }
                    continue;
                }
                match (w.word.text.as_str(), w.args.as_slice()) {
                    // an ordinate along the face's normal, bounded one way
                    ("distance", args) => {
                        let along_n = w.sel("along").as_deref() == Some("n");
                        let (Some((cmp, None)), Some((t, s))) = (w.bound(), w.dim()) else {
                            return None;
                        };
                        if !along_n || w.grow().is_some() || args.len() != 3 {
                            return None;
                        }
                        let slot = match cmp { Cmp::Ge => &mut lo, Cmp::Le => &mut hi, Cmp::In => return None };
                        if slot.replace((f, number(t, s)?)).is_some() {
                            return None;
                        }
                    }
                    ("coincident", args) if turn.is_none() => {
                        let mut under = None;
                        let mut over = None;
                        for a in args {
                            match a {
                                OpArg::Named(n, Arg::Ref(r)) if n.text == "under" => under = Some(r.clone()),
                                OpArg::Over { key, ends: Some([a, b]) } if key.text == "t" => {
                                    over = Some((number(&a.0, a.1)?, number(&b.0, b.1)?));
                                }
                                _ => return None,
                            }
                        }
                        let axis = line(&under?)?;
                        turn = Some((f, axis, over?));
                    }
                    _ => return None,
                }
            }
            StmtKind::Set(s) => sets.push((s.name.text.clone(), &s.lit)),
            StmtKind::Measured(m) if lean.is_none() => lean = Some(m),
            _ => return None,
        }
    }
    if let Some((f, axis, (from, to))) = turn {
        if inside.is_some() || lo.is_some() || hi.is_some() || !sets.is_empty() || lean.is_some() {
            return None;
        }
        // the interval as written: which end is nothing is a number's to say, where the ends are
        // evaluated (`Walk::off_its_face`, `program::solids::build`)
        return Some(of_a_face((Sweep::Revolve { axis, from: Some(from), to: Some(to) }, f)));
    }
    // a section unbounded along its normal: the prism through everything, naming no body — the
    // evaluator bounds it by every body it is cut from (`solid::uses`)
    if let (Some(f), None, None, true, None) = (&inside, &lo, &hi, sets.is_empty(), lean) {
        return Some(of_a_face((Sweep::Through, f.clone())));
    }
    let ((fa, from), (fb, to)) = (lo?, hi?);
    if fa.root.text != fb.root.text {
        return None;
    }
    // undrafted: the section is the set's own; drafted: what the lean says
    let draft = match (inside, lean) {
        (Some(f), None) if f.root.text == fa.root.text && sets.is_empty() => None,
        (None, Some(m)) => Some(lean_of(m, &sets, p, &fa, &face, &number)?),
        _ => return None,
    };
    Some(of_a_face((Sweep::Prism { from, to, draft }, fa)))
}

/// **What a body occupies under a motion** (#744): the set of one statement, `p in T at(under: m) t`
/// for some `t` of an interval, a declared parameter's or the whole roll — read into its relation as
/// `p inside(under: m, over t in (a, b)) T`, `T` a solid.  In place in `solid(…)`,
/// under a name of its own, or as a family's body, it is the same set, and is the same sweep.  Or
/// `p coincident(over s) F`, a face of the drawing as the declared parameter `s` runs (#398 B).
fn moved(lit: &SetLit, bind: &dyn Fn(&str) -> Option<Bound>,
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
        "inside" => true,
        "coincident" => over_declared,
        _ => false,
    };
    if !reads || p.root.text != lit.bound.text || !p.path.is_empty() {
        return None;
    }
    // what a name is, and of what kind where that is known: what the call gives it, with the
    // members read of that, or where the set is written by hand the name itself
    let entity = |r: &Ref| -> Option<(Ref, Option<EntKind>)> {
        let (mut read, kind) = match bind(&r.root.text)? {
            Bound::Ref(a, k) => (a, k),
            Bound::Own(k) => (Ref { path: Vec::new(), ..r.clone() }, k),
            Bound::Text(..) => return None,
        };
        read.path.extend(r.path.iter().cloned());
        Some((read, kind.filter(|_| r.path.is_empty())))
    };
    // a face carried by a motion is a region's (`solid/carried.rs`); a line or a point is the
    // builder's to refuse in its words (`program::solids`), with what is told apart later
    let (of, kind) = entity(tool)?;
    // — but over a declared parameter, the path's own number, a face family (#243)
    if w.word.text == "inside" && kind == Some(EntKind::Face) && !over_declared {
        return None;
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
/// := { q | q outside F }` and `y := { q | q inside F }`, `F` the face `on`, read off the bound's
/// tree: `θ`, bound.
fn lean_of(m: &crate::syntax::Measured, sets: &[(String, &SetLit)], p: &str, on: &Ref,
           face: &dyn Fn(&Ref) -> Option<Ref>, number: &dyn Fn(&str, Span) -> Option<Arg>)
    -> Option<Arg> {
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
    if [&fa, &fb, &f].iter().any(|g| g.root.text != on.root.text) {
        return None;
    }
    number(&tangent_of(text)?, span)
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
