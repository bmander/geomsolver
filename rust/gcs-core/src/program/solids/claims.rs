//! Solid claims, face bearing and placement after construction.
use super::*;

/// Apply solid claims after body construction, preserving statement spans for diagnostics.  What
/// each claim over measurements in a swept claim is judged over (#74), by its place among them.
pub(in crate::program) fn solid_claims(
    sk: &mut Sketch,
    res: &Resolver,
    map: &mut SourceMap,
    body: &[&Stmt],
    skip: &BTreeSet<StmtId>,
    diags: &mut Vec<Diag>,
) -> Vec<(u32, crate::model::Sweep)> {
    let mut swept = Vec::new();
    // A claim over a sweep is the *same* claims with an interval attached, so both forms go
    // through one reader: the block says how its body is judged and asserts nothing itself.
    for st in body {
        match &st.kind {
            StmtKind::Relation(_) => solid_claim(sk, res, st, st, None, map, skip, diags),
            StmtKind::ClaimOver(c) if !skip.contains(&st.id) => {
                let over = match sweep_of_claim(sk, res, c, st, diags) {
                    Some(o) => o,
                    None => continue,
                };
                for inner in &c.body {
                    solid_claim(sk, res, inner, st, Some(&over), map, skip, diags);
                }
                // a frame's roll places solids again and moves no geometry
                if over.motion().is_some() && !c.measured.is_empty() {
                    diags.push(Diag::within(Code::E040, c.formal.span, st.id, format!(
                        "a claim over the roll of `{n}` reads the solids placed under it, and \
                         turns no geometry a claim measures: write the frame's value over a \
                         declared parameter (`param t: Angle over (a, b)`, `{}`) and claim \
                         over `t`", tied(sk, over.motion(), over.name()), n = over.name())));
                } else {
                    swept.extend(c.measured.iter().map(|&k| (k, over.clone())));
                }
                map.record(st, Made::Gauge);
            }
            _ => {}
        }
    }
    swept
}

/// A statement of a swept claim's body that is no claim a sweep judges (#74), refused: left
/// alone it would read as one that held.
fn unswept(sk: &Sketch, st: &Stmt, what: &str, over: &crate::model::Sweep,
           diags: &mut Vec<Diag>) {
    diags.push(Diag::within(Code::E040, st.span, st.id, format!(
        "a claim over `{n}` judges solids (`clear`, `fits`, `every q in a: q in b`), measurements \
         (`distance(p, l) >= 2mm`, `angle(l1, l2) <= 5deg`){}, and {what} is neither: claim what it \
         comes to as a measurement, or claim it by itself where the drawing solved",
        match sk.parameters.contains_key(over.name()) {
            true => " and bounds (`p distance(>= 2mm) l`)",
            false => "",
        }, n = over.name())));
}

/// The claim `st`, which stands where `at` does: itself, or the swept claim it is written in.
#[allow(clippy::too_many_arguments)]
fn solid_claim(
    sk: &mut Sketch,
    res: &Resolver,
    st: &Stmt,
    at: &Stmt,
    over: Option<&crate::model::Sweep>,
    map: &mut SourceMap,
    skip: &BTreeSet<StmtId>,
    diags: &mut Vec<Diag>,
) {
    let StmtKind::Relation(r) = &st.kind else {
        if let Some(over) = over {
            unswept(sk, st, "this", over, diags);
        }
        return;
    };
    if skip.contains(&st.id) {
        return;
    }
    let Some(w) = r.form.written() else {
        if let Some(over) = over {
            unswept(sk, st, "this", over, diags);
        }
        return;
    };
    if on_face(sk, res, st, r, over, map, diags) || touching(sk, res, st, w, over, map, diags) {
        return;
    }
    let Some(word) = crate::constraints::solid_word(&w.word.text) else {
        if let Some(over) = over {
            unswept(sk, st, &format!("`{}`", w.spelled()), over, diags);
        }
        return;
    };
    // a point inside a plane is a bound, and a point against a solid's faces or where an edge
    // ends a region's term, not a claim about solids (§9.6, #183, `constrain`'s one reading)
    if !matches!(crate::program::relations::shape(sk, res, w), crate::program::relations::Shape::Other) {
        if let Some(over) = over {
            unswept(sk, st, &format!("this `{}`", w.spelled()), over, diags);
        }
        return;
    }
    if w.fixity == crate::constraints::Fixity::Prefix {
        among(sk, res, st, at, &w.ops, over, map, diags);
        return;
    }
    let mut say = |code: Code, span: Span, m: String| {
        diags.push(Diag::within(
            code,
            span,
            st.id,
            m,
        ));
    };
    // **it is a claim whether or not it says so.**  These words cannot act — there is no row for
    // them — so a document that writes one without `claim` is saying the same thing, and refusing
    // it would be a rule about spelling rather than about meaning.  Written *with* `claim` is the
    // reading to prefer, and the printer spells it that way.
    if w.ops.len() != 2 {
        say(
            Code::E040,
            st.span,
            format!("`{}` relates two solids", word.as_str()),
        );
        return;
    }
    let w_ops = &w.ops;
    let mut ends = Vec::new();
    // (what names nothing first: what the other is wanted to be is told by it, #1908)
    let (missing, found): (Vec<_>, Vec<_>) = w.ops.iter().partition(|o| res.lookup(o).is_none());
    // (of `p in x`, `p` a point, what is wrong is that `x` is no set, #1952)
    let of_a_point = w.lowered.any()
        && res.lookup(&w.ops[0]).is_some_and(|e| e.kind == EntKind::Point);
    let found: Vec<_> = match of_a_point {
        true => found.into_iter().rev().collect(),
        false => found,
    };
    for o in missing.into_iter().chain(found) {
        match res.lookup(o) {
            Some(e) if e.kind == EntKind::Solid => ends.push(e.idx),
            Some(e) => {
                // `p in x`, `x` no set, written in the notation of sets (#783): a point on an
                // entity is `coincident` with it
                let m = if w.lowered.any() {
                    in_no_set(w, crate::syntax::bound_name(&o.root.text).unwrap_or(&o.root.text),
                              e.kind)
                } else {
                    format!("`{}` relates solids, and `{}` is {}", word.as_str(), o.root.text,
                            e.kind.a())
                };
                say(Code::E040, o.span, m);
                return;
            }
            None => {
                say(
                    Code::E101,
                    o.span,
                    format!("no such entity: `{}`", o.root.text),
                );
                return;
            }
        }
    }
    use crate::model::{Length, SolidRequirement};
    let requirement = match (word.takes_gap(), w.args.as_slice()) {
        (false, []) => SolidRequirement::Inside,
        (true, [crate::syntax::OpArg::Dim(text, span)]) => {
            match crate::flatten::value_aff(text, &BTreeMap::new(), sk.units) {
                Ok(v)
                    if v.c.is_finite()
                        && v.dim
                            .require(crate::units::Dim::LENGTH, word.as_str())
                            .is_ok() =>
                {
                    let length = crate::units::Dim::LENGTH;
                    let read = v.taken(length, word.as_str())
                        .and_then(|v| Ok((v.c, crate::own_units::kept(sk, text, length)?)));
                    let gap = match read {
                        Ok((v, text)) => Length::written(v, text.trim().to_string()).unwrap(),
                        Err(m) => {
                            say(Code::E103, *span, format!("`{text}`: {m}"));
                            return;
                        }
                    };
                    match word {
                        crate::constraints::SolidWord::Fits => SolidRequirement::Fits { gap },
                        crate::constraints::SolidWord::Clear => SolidRequirement::Clear { gap },
                        _ => unreachable!(),
                    }
                }
                _ => {
                    say(
                        Code::E103,
                        *span,
                        format!("`{}` asks for a finite length", word.as_str()),
                    );
                    return;
                }
            }
        }
        (true, []) => {
            let w = word.as_str();
            let mut m = format!("`{w}` asks for room: `{w}(2mm)`");
            // no room is asked where they may touch, which is said of every two of several (#1894)
            if crate::constraints::among_word(w) {
                let named = |o: &crate::syntax::Ref| crate::syntax::ref_text(o);
                m += &format!("; that they share no material, and may touch, is `claim {w} [{}, {}]`",
                              named(&w_ops[0]), named(&w_ops[1]));
            }
            say(Code::E040, st.span, m);
            return;
        }
        _ => {
            say(
                Code::E040,
                st.span,
                format!(
                    "`{}` takes {}",
                    word.as_str(),
                    if word.takes_gap() {
                        "exactly one length argument"
                    } else {
                        "no arguments"
                    }
                ),
            );
            return;
        }
    };
    // **what a claim over the roll of motion `m` leaves standing** (#904 A11): a sweep advances
    // only the placements under `m` (`diagnose::solid_claims`), so a solid the claim names that is
    // read at an instant of another frame's motion — a planet in a train claimed over its sun's
    // frame — is judged where it was read, however the two frames' ratios tie them.  Only the
    // solids it names: a copy placed at an instant inside a body it names is how a pattern is
    // drawn (a wheel's spokes, `hypoid_drive`), and stands still because it is drawn still
    if let Some((sweep, m)) = over.and_then(|o| Some((o, o.motion()?))) {
        for (o, &end) in w.ops.iter().zip(&ends) {
            let s = &sk.solids[end as usize];
            let SolidDef::Placed { motion, .. } = s.def else { continue };
            if motion == m { continue; }
            let frame = &sk.motions[motion as usize].name;
            diags.push(Diag::within(Code::W117, o.span, st.id, format!(
                "`{}` stands still through this claim: it is read at an instant of `{frame}`, and \
                 a claim over `{f}` turns only what is placed under `{f}`.  To run frames \
                 together, state each one's value over one declared parameter in place of its \
                 ratio (`param t: Angle over (a, b)`, then `{}`), draw each solid at its frame \
                 (`s := x at {frame}`) and claim over `t`",
                s.name, tied(sk, Some(motion), frame), f = sweep.name())));
        }
    }
    sk.solid_claims.push(crate::model::SolidClaim::new(requirement, ends[0], ends[1],
        over.cloned(), st.id.0));
    map.record(st, Made::Gauge);
}

/// **That no two of several solids share material** (#1894), `clear pump`: every two of the parts of
/// an instance named, of the solids named, or — nothing named — of the instance the statement stands
/// in, the whole drawing at its top.  Which solids are parts is `model::objects`', read once every
/// solid stands (`ClearAmong::solids`).
#[allow(clippy::too_many_arguments)]
fn among(sk: &mut Sketch, res: &Resolver, st: &Stmt, at: &Stmt, ops: &[crate::syntax::Ref],
         over: Option<&crate::model::Sweep>, map: &mut SourceMap, diags: &mut Vec<Diag>) {
    if let Some(s) = over.filter(|s| !s.is_declared()) {
        diags.push(Diag::within(Code::E040, st.span, st.id, format!(
            "that no two solids share material is judged along a parameter the drawing declares, \
             `param t: Angle over (a, b)`, and `{0}` is none: claim over one{1}, or claim each \
             pair along `{0}`, `a clear(0mm) b`", s.name(),
            s.motion().map_or(String::new(), |m| format!(", the frame's value stated by it (`{}`)",
                                                         tied(sk, Some(m), s.name()))))));
        return;
    }
    let said: Vec<String> =
        ops.iter().map(|o| super::super::public_path(&crate::syntax::ref_text(o))).collect();
    let mut claim = crate::model::ClearAmong {
        said: match &said[..] {
            [] => String::new(),
            [one] => one.clone(),
            many => format!("[{}]", many.join(", ")),
        },
        inside: None, named: vec![], held: vec![], whole: false, over: over.cloned(),
        stmt: st.id.0,
    };
    for (o, name) in ops.iter().zip(&said) {
        match res.lookup(o) {
            Some(e) if e.kind == EntKind::Solid => claim.named.push(e.idx),
            Some(e) => {
                diags.push(Diag::within(Code::E040, o.span, st.id, format!(
                    "`clear` is claimed of solids and of instances of components, and `{name}` is {}",
                    e.kind.a())));
                return;
            }
            None => {
                let held = res.bodies_under(sk, &crate::syntax::ref_text(o));
                if held.is_empty() {
                    let prefix = format!("{}.", crate::syntax::ref_text(o));
                    let made = map.instances.iter().any(|i| i.prefix == prefix);
                    // (what names nothing may have been said where its name was read)
                    if made || !diags.iter().any(|d| d.code == Code::E101 && d.span == o.span) {
                        let (code, m) = match made {
                            true => (Code::E040, format!("`{name}` is an instance with no solid in it")),
                            false => (Code::E101, format!("no such entity: `{name}`")),
                        };
                        diags.push(Diag::within(code, o.span, st.id, m));
                    }
                    return;
                }
                claim.held.extend(held.iter().map(|&i| i as u32));
            }
        }
    }
    if ops.is_empty() {
        let here = crate::program::InstPath(at.path.clone());
        let inmost = map.instances.iter().filter(|i| i.drawn && i.contains(&here))
            .max_by_key(|i| i.path.0.len());
        match inmost.and_then(|i| i.prefix.strip_suffix('.')) {
            Some(name) => {
                claim.inside = Some(super::super::public_path(name));
                claim.held = res.bodies_under(sk, name).iter().map(|&i| i as u32).collect();
            }
            None => claim.whole = true,
        }
    }
    sk.clear_among.push(claim);
    map.record(st, Made::Gauge);
}

/// The statement tying joint node `m`, of the frame `name`, to a declared `t` as the roll turns
/// it: its value where it has moved at `t` (#398 D).
fn tied(sk: &Sketch, m: Option<u32>, name: &str) -> String {
    use crate::model::MotionDef;
    let value = match m.map(|m| &sk.motions[m as usize].def) {
        Some(MotionDef::Rotation { ratio, .. } | MotionDef::Turn { ratio, .. }
             | MotionDef::Joint { ratio, .. }) if *ratio != 0.0 => match *ratio {
            1.0 => "t".to_string(),
            -1.0 => "-t".to_string(),
            r => format!("{} * t", crate::syntax::num(r)),
        },
        Some(MotionDef::Translation { advance, .. } | MotionDef::Joint { advance, .. }) => {
            format!("{}{} * t / 360deg", crate::syntax::num(*advance), sk.units.name())
        }
        _ => "t".to_string(),
    };
    format!("fix(value == {value}) {name}")
}

/// **A curve said to lie on a face** (#1394): `score in plate.body.far`, stated or claimed, put
/// on the drawing's list of them (`Sketch::on_faces`) for the diagnosis to read off the exact
/// face — whether `st` is one.  What it lays in the face's plane, where it is stated, are rows of
/// their own (`flatten::faces`).
fn on_face(sk: &mut Sketch, res: &Resolver, st: &Stmt, r: &crate::ir::Relation,
           over: Option<&crate::model::Sweep>, map: &mut SourceMap, diags: &mut Vec<Diag>) -> bool {
    use crate::model::{EntKind, OnFace};
    // inside a `claim over` neither spelling has been read before here (`flatten::faces` reads a
    // statement's own), and both are refused as one
    let Some(w) = r.form.written().filter(|w| w.lowered == crate::syntax::Lowered::Every
        || over.is_some() && w.lowered == crate::syntax::Lowered::Set) else { return false };
    let [score, on] = &w.ops[..] else { return false };
    let Some(curve) = res.entity(sk, score).filter(|e| {
        matches!(e.kind, EntKind::Line | EntKind::Arc | EntKind::Circle | EntKind::Spline)
    }) else { return false };
    let face = match res.operand(sk, on) {
        Ok(f) => f.faces().filter(|f| !f.path.is_whole()),
        Err(_) => None,
    };
    let Some(face) = face else {
        if w.lowered != crate::syntax::Lowered::Every {
            return false;
        }
        diags.push(Diag::within(Code::E040, on.span, st.id, format!("a curve lies on a face of a \
            solid, `{}.far`, and `{0}` is none", crate::syntax::ref_text(on))));
        return true;
    };
    if let Some(over) = over {
        unswept(sk, st, "a curve on a face", over, diags);
        return true;
    }
    if !is_a_face(sk, &face, on, st, diags) {
        return true;
    }
    let name = map.name_of(curve).cloned().unwrap_or_else(|| crate::model::entity_name(curve));
    let name = super::super::public_path(&name);
    sk.on_faces.push(OnFace { curve, name, face, claim: r.claim, stmt: st.id.0 });
    map.record(st, Made::Gauge);
    true
}

/// Whether `face`, written `on`, is one its solid has or had: a face there never was is said as
/// that, and one a cut left nothing of is the judgement's to say.
fn is_a_face(sk: &Sketch, face: &crate::model::FaceRef, on: &Ref, st: &Stmt,
             diags: &mut Vec<Diag>) -> bool {
    use crate::model::Named;
    let paths = crate::solid::faces::face_paths(sk, face.solid as usize);
    // (a set of faces holds none its solid does not list)
    let named = match &face.path { Named::Path(p) => p.split_last(), Named::Set { .. } => None };
    let Some((_, before)) = named.filter(|_| {
        !paths.is_empty() && !paths.iter().any(|p| p.named_by(&face.path))
    }) else { return true };
    let there = names_past(&paths, before);
    let of = crate::syntax::ref_text(on);
    let of = of.rsplit_once('.').map_or(of.as_str(), |(p, _)| p);
    diags.push(Diag::within(Code::E040, on.span, st.id, format!("`{}` names no face: \
        `{of}` has a side for each edge it names, and its ends{}", crate::syntax::ref_text(on),
        crate::vocab::here(&there))));
    false
}

/// The names a reader may write next after `before`, of the faces `paths`, each once.
fn names_past<'a>(paths: &'a [crate::solid::faces::FacePath], before: &[String]) -> Vec<&'a str> {
    let mut there: Vec<&str> = paths.iter().filter(|p| p.matches(before))
        .filter_map(|p| p.segments().nth(before.len())).collect();
    let mut seen = BTreeSet::new();
    // (a file's own faces have no name to write)
    there.retain(|n| !n.starts_with(crate::model::GIVEN_FACE) && seen.insert(*n));
    there
}

/// **Two faces of two solids claimed to touch** (#1895): `ring.back touches shaft.shoulder`, put
/// on the drawing's list of them (`Sketch::face_touches`) for the diagnosis to read off the exact
/// faces — whether `st` is one, or was meant for one and is refused.  A claim whether or not it
/// says so, as every word between solids is: nothing here holds a solid anywhere.
fn touching(sk: &mut Sketch, res: &Resolver, st: &Stmt, w: &crate::syntax::Written,
            over: Option<&crate::model::Sweep>, map: &mut SourceMap, diags: &mut Vec<Diag>)
    -> bool {
    if !crate::program::relations::faces_touch(sk, res, w) {
        return false;
    }
    let text = crate::syntax::ref_text;
    let mut say = |span: Span, m: String| {
        diags.push(Diag::within(Code::E040, span, st.id, m));
        true
    };
    if !w.args.is_empty() {
        return say(st.span, "`touches` between two faces takes nothing in parentheses: they lie \
            on one surface, face opposite ways and share area".into());
    }
    let mut ends = Vec::new();
    for o in &w.ops {
        match res.operand(sk, o) {
            Ok(Operand::Face(f)) if !f.surface => ends.push(f),
            Ok(Operand::Face(_)) => return say(o.span, format!("`touches` relates two faces, each \
                bounded by its edges, and `{}` is the surface one lies on: write the face itself",
                text(o))),
            Ok(Operand::Ent(e) | Operand::Body(e)) if e.kind == EntKind::Solid => {
                let paths = crate::solid::faces::face_paths(sk, e.i());
                return say(o.span, format!("`touches` relates a face to a face, and `{0}` is a \
                    solid: name the face of it that touches, `{0}.{1}`{2}", text(o),
                    names_past(&paths, &[]).first().unwrap_or(&"far"),
                    crate::vocab::here(&names_past(&paths, &[]))));
            }
            Ok(Operand::Ent(e)) => return say(o.span, format!("`touches` relates a face to a \
                face, and `{}` is {}", text(o), e.kind.a())),
            Ok(_) => return say(o.span, format!("`touches` relates a face to a face, and `{}` is \
                none", text(o))),
            Err(m) => return say(o.span, m),
        }
    }
    let [a, b] = <[_; 2]>::try_from(ends).expect("two operands");
    if a.solid == b.solid {
        return say(st.span, format!("`{}` and `{}` are faces of one solid: `touches` is claimed \
            of the faces of two", text(&w.ops[0]), text(&w.ops[1])));
    }
    if let Some(over) = over {
        unswept(sk, st, "one face touching another", over, diags);
        return true;
    }
    if is_a_face(sk, &a, &w.ops[0], st, diags) && is_a_face(sk, &b, &w.ops[1], st, diags) {
        sk.face_touches.push(crate::model::FaceTouch { a, b, stmt: st.id.0 });
        map.record(st, Made::Gauge);
    }
    true
}

/// **The stretch a limit holds along** (#74): a declared parameter's, and its ends as numbers.
pub(in crate::program) fn stretch(
    cx: &mut crate::program::elaborate::Elab<'_>,
    over: &crate::syntax::Stretch,
    st: &Stmt,
) -> Option<crate::constraints::Stretch> {
    let name = crate::syntax::ref_text(&over.formal);
    if !cx.sk.parameters.contains_key(&name) {
        cx.diags.push(Diag::within(Code::E040, over.formal.span, st.id, format!(
            "limits hold over a parameter the drawing declares, `param {name}: Angle over (a, \
             b)`, and `{name}` is none")));
        return None;
    }
    let c = crate::ir::ClaimOver {
        formal: over.formal.clone(), seen_from: None, from: over.from.clone(),
        to: over.to.clone(), body: Vec::new(), measured: Vec::new(), span: over.span,
    };
    let s = sweep_of_claim(&mut cx.sk, &cx.res, &c, st, &mut cx.diags)?;
    Some(crate::constraints::Stretch { name, from: s.from(), to: s.to() })
}

/// The interval a swept claim runs over: a free variable of the drawing, a declared parameter or
/// a frame's roll, and where it goes.
fn sweep_of_claim(
    sk: &mut Sketch,
    res: &Resolver,
    c: &crate::ir::ClaimOver,
    st: &Stmt,
    diags: &mut Vec<Diag>,
) -> Option<crate::model::Sweep> {
    let mut say = |code: Code, span: Span, m: String| {
        diags.push(Diag::within(
            code,
            span,
            st.id,
            m,
        ));
    };
    let name = crate::syntax::ref_text(&c.formal);
    // **a frame's roll** (#383): the claim read at every pose of the solids placed under its
    // motion, seen from the frame named where one is
    let framed = res.lookup(&c.formal).is_some_and(|e| e.kind == crate::model::EntKind::Frame);
    let motion = match framed {
        false => None,
        true => match crate::program::motions::reading(sk, res, &c.formal,
            crate::program::motions::Seen::from(c.seen_from.as_ref()), None) {
            Ok(m) => Some(EntRef::new(crate::model::EntKind::Motion, m)),
            Err(message) => {
                say(Code::E040, c.formal.span, message);
                return None;
            }
        },
    };
    // **a declared parameter** (#633), `param t: Angle over (a, b)`: the drawing followed along
    // it and read at each sample, the solids drawn in a frame whose value reads it placed there
    let declared = match motion {
        None if sk.free_number(&name).is_none() => sk.parameters.get(&name).cloned(),
        _ => None,
    };
    // **a free variable, and nothing else**: a `param` is a number the document already fixed,
    // and sweeping it would be sweeping a constant
    if motion.is_none() && declared.is_none() && sk.free_number(&name).is_none() {
        if res.lookup(&c.formal).is_some() {
            say(
                Code::E040,
                c.formal.span,
                format!("`{name}` is geometry, not a free variable or a frame that moves"),
            );
        } else {
            say(
                Code::E040,
                c.formal.span,
                format!(
                    "`{name}` is not a free variable, a declared parameter or a motion of this \
                         drawing: a swept claim runs along an unknown the solver answers for, a \
                         `param {name}: Angle over (a, b)` the drawing follows, or a motion's roll"
                ),
            );
        }
        return None;
    }
    let dimension = match (&motion, &declared) {
        (Some(_), _) => crate::units::Dim::ANGLE,
        (None, Some(p)) => p.dim,
        (None, None) => *sk.free_dimensions.get(&name)?,
    };
    // Free parameters are stored in user units. In particular, an angular unknown is in
    // degrees; its readers' affine coefficients own the radians conversion into kernels.
    // Check the inferred variable dimension before assigning either endpoint.
    let mut num = |a: &crate::syntax::Arg, what: &str| -> Option<f64> {
        let crate::syntax::Arg::Dim { text, span } = a else {
            say(
                Code::E103,
                st.span,
                format!(
                    "`{what}` for `{name}` must be a finite {}",
                    dimension.name()
                ),
            );
            return None;
        };
        match crate::flatten::value_aff(text, &BTreeMap::new(), sk.units) {
            Ok(v) if v.c.is_finite() && v.dim.require(dimension, &name).is_ok() => {
                match v.taken(dimension, &name) {
                    Ok(v) => Some(v.c),
                    Err(m) => {
                        say(Code::E103, *span, format!("`{text}`: {m}"));
                        None
                    }
                }
            }
            Ok(_) => {
                say(
                    Code::E103,
                    *span,
                    format!(
                        "`{what}` for `{name}` must be a finite {}",
                        dimension.name()
                    ),
                );
                None
            }
            Err(e) => {
                say(Code::E103, *span, format!("`{what}`: {e}"));
                None
            }
        }
    };
    let (from, to) = (num(&c.from, "from")?, num(&c.to, "to")?);
    // a stretch of the parameter's own interval, the drawing followed nowhere else — or of a
    // parameter that runs a whole turn, a window of one turn at most, which may pass its start (#74)
    let within = |p: &crate::model::Running| if crate::follow::whole_turn(p) {
        from < p.to && to > p.from && to - from <= 360.0 + 1e-9
    } else {
        from >= p.from && to <= p.to
    };
    if let Some(p) = declared.as_ref().filter(|p| from >= to || !within(p)) {
        let end = |v: f64| p.dim.number_text(v, sk.units);
        let turn = if crate::follow::whole_turn(p) { ", a turn at most where it passes an end" }
            else { "" };
        say(
            Code::E103,
            st.span,
            format!(
                "a claim over `{name}` runs over an increasing stretch of its interval, ({}, {})\
                 {turn}",
                end(p.from),
                end(p.to)
            ),
        );
        return None;
    }
    let over = crate::model::Running::new(name, dimension, from, to);
    Some(match declared {
        Some(_) => crate::model::Sweep::declared(over),
        None => crate::model::Sweep::new(over, motion.map(|e| e.idx)),
    })
}

/// `p in x`, `x` of kind `is` and no set, written in the notation of sets (#783).
pub(crate) fn in_no_set(w: &crate::syntax::Written, name: &str, is: EntKind) -> String {
    format!("`{}` relates a point to a set, a face or a solid, and `{name}` is {}: a point on it is \
             `coincident`", w.spelled(), is.a())
}
