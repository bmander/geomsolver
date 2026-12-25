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
            StmtKind::Relation(_) => solid_claim(sk, res, st, None, map, skip, diags),
            StmtKind::ClaimOver(c) if !skip.contains(&st.id) => {
                let over = match sweep_of_claim(sk, res, c, st, diags) {
                    Some(o) => o,
                    None => continue,
                };
                for inner in &c.body {
                    solid_claim(sk, res, inner, Some(&over), map, skip, diags);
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
fn unswept(st: &Stmt, what: &str, over: &crate::model::Sweep, diags: &mut Vec<Diag>) {
    diags.push(Diag::within(Code::E040, st.span, st.id, format!(
        "a claim over `{}` judges solids (`clear`, `fits`, `every q in a: q in b`) and \
         measurements (`distance(p, l) >= 2mm`, `angle(l1, l2) <= 5deg`), and {what} is neither: \
         claim what it comes to as a measurement, or claim it by itself where the drawing solved",
        over.name())));
}

fn solid_claim(
    sk: &mut Sketch,
    res: &Resolver,
    st: &Stmt,
    over: Option<&crate::model::Sweep>,
    map: &mut SourceMap,
    skip: &BTreeSet<StmtId>,
    diags: &mut Vec<Diag>,
) {
    let StmtKind::Relation(r) = &st.kind else {
        if let Some(over) = over {
            unswept(st, "this", over, diags);
        }
        return;
    };
    if skip.contains(&st.id) {
        return;
    }
    let Some(w) = r.form.written() else {
        if let Some(over) = over {
            unswept(st, "this", over, diags);
        }
        return;
    };
    let Some(word) = crate::constraints::solid_word(&w.word.text) else {
        if let Some(over) = over {
            unswept(st, &format!("`{}`", w.spelled()), over, diags);
        }
        return;
    };
    // a point inside a plane is a bound, and a point against a solid's faces or where an edge
    // ends a region's term, not a claim about solids (§9.6, #183, `constrain`'s one reading)
    if !matches!(crate::program::relations::shape(sk, res, w), crate::program::relations::Shape::Other) {
        if let Some(over) = over {
            unswept(st, &format!("this `{}`", w.spelled()), over, diags);
        }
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
    let mut ends = Vec::new();
    for o in &w.ops {
        match res.lookup(o) {
            Some(e) if e.kind == EntKind::Solid => ends.push(e.idx),
            Some(e) => {
                // `p in x`, `x` no set, written in the notation of sets (#783): a point on an
                // entity is `coincident` with it
                let m = if w.lowered.any() {
                    format!("`{}` relates a point to a set, a face or a solid, and `{}` is {}: a \
                             point on it is `coincident`", w.spelled(), o.root.text, e.kind.a())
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
                    let gap = Length::written(v.c, text.trim().to_string()).unwrap();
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
            say(
                Code::E040,
                st.span,
                format!(
                    "`{}` asks for room: `{}(2mm)`",
                    word.as_str(),
                    word.as_str()
                ),
            );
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
        true => match crate::program::motions::reading(sk, res, &c.formal, c.seen_from.as_ref(), None) {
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
            Ok(v) if v.c.is_finite() && v.dim.require(dimension, &name).is_ok() => Some(v.c),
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
    // a stretch of the parameter's own interval: the drawing is followed nowhere else
    if let Some(p) = declared.as_ref().filter(|p| from < p.from || to > p.to || from >= to) {
        let end = |v: f64| p.dim.number_text(v, sk.units);
        say(
            Code::E103,
            st.span,
            format!(
                "a claim over `{name}` runs over an increasing stretch of its interval, ({}, {})",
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
