//! **Frames' joints** (#383, `docs/frames-plan.md`): a frame's motion is three members —
//! `f.axis`, `f.ratio`, `f.advance` — held by relations like anything else, and lowered here to the
//! motion node every reader of a motion reads (`Sketch::motions`).  What kind of motion a joint is
//! has to be known before the solve by the readers that build with the drawing (a profile in the
//! plane, an envelope the solve holds), so it is read off **the statements holding its axis**, as
//! `views::origins_on_axes` reads which axes are wholly held: the axis on a drawn line is a turn
//! about that line (or with a ratio stated 0 a slide along it); through a point of a view and
//! parallel to the view's normal, a turn in that view about the point; anything else a joint about
//! the axis as the solve leaves it, which only the readers after the solve take.  Its numbers are
//! what a `fix` states (which `std.Turn`, `std.Spin` and `std.Slide` write), and a number none
//! states is the solve's to find (`MotionE::numbers`).
//!
//! A reading names a frame `under:`, or leaves it out for what its tool rides on, and may name the
//! frame it is seen from, `seen_from:` (`reading_of`): the relative of the two frames' nodes,
//! minted once.
use super::resolve::Resolver;
use super::{Code, Diag, SourceMap};
use crate::ir::{Operation, PathStep, Statement};
use crate::model::{entity_name, EntKind, EntRef, MotionDef, MotionE, Rail, Sketch};
use crate::syntax::{Arg, OpArg, Ref, StmtId};
use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};

/// What the statements say of one joint: the numbers its `fix` states, and what its axis is held
/// to.
#[derive(Default)]
struct Held {
    ratio: Option<f64>,
    advance: Option<f64>,
    line: Option<usize>,
    point: Option<usize>,
    parallel: Option<EntRef>,
    /// The path the axis is held along, and the statement saying so (#398 C).
    guide: Option<(Rail, StmtId)>,
    /// The statement holding the axis on `line`, where the line is what a `path` formal was given.
    given: Option<StmtId>,
}

/// Every jointed frame's motion node, read off the statements that hold it.
pub(super) fn motions(sk: &mut Sketch, res: &mut Resolver, map: &SourceMap, body: &[&Statement],
                      skip: &BTreeSet<StmtId>, on_paths: &BTreeSet<(StmtId, Vec<PathStep>)>,
                      diags: &mut Vec<Diag>) {
    for f in 0..sk.frames.len() {
        let Some(joint) = sk.frames[f].joint.clone() else { continue };
        let frame = EntRef::frame(f);
        let axis = EntRef::new(EntKind::Axis, joint.axis as usize);
        let name = map.name_of(frame).cloned().unwrap_or_else(|| entity_name(frame));
        let mut held = Held::default();
        for st in body.iter().filter(|st| !skip.contains(&st.id)) {
            let Operation::Relation(r) = &st.kind else { continue };
            let Some(w) = r.form.written() else { continue };
            if r.claim {
                continue;
            }
            let ent = |x: &Ref| res.entity(sk, x);
            match w.word.text.as_str() {
                "fix" if w.ops.first().and_then(ent) == Some(frame) => {
                    for a in &w.args {
                        let OpArg::Slot { key, arg } = a else { continue };
                        let slot = match key.text.as_str() {
                            "ratio" => &mut held.ratio,
                            "advance" => &mut held.advance,
                            _ => continue,
                        };
                        // a number pinned to an unknown is the solve's to find (stage 5), seeded
                        // where the unknown is
                        match arg {
                            Arg::Seed { value, .. } => *slot = Some(*value),
                            Arg::Tie { seed, .. } => {
                                let q = if key.text == "ratio" { joint.ratio }
                                    else { joint.advance };
                                if let Some(v) = seed {
                                    sk.params[q as usize].value = *v;
                                }
                            }
                            _ => {}
                        }
                    }
                }
                // the joint's words hold its axis the way the line it is held to runs (#535)
                "coincident" | "parallel" if w.ops.len() == 2 && w.args.iter().all(|a| {
                    matches!(a, OpArg::Named(k, _) if k.text == "sense")
                }) => {
                    let (a, b) = (ent(&w.ops[0]), ent(&w.ops[1]));
                    // held along a named chain of lines and arcs, a path of its links (#880)
                    let chain = match (a, b) {
                        (Some(a), _) if a == axis => res.chain(sk, &w.ops[1]),
                        (_, Some(b)) if b == axis => res.chain(sk, &w.ops[0]),
                        _ => None,
                    };
                    if let ("coincident", Some((links, closed))) = (w.word.text.as_str(), chain) {
                        let rail = Rail { links, chain: true, closed, reversed: false };
                        held.guide = Some((rail, st.id));
                        continue;
                    }
                    let other = match (a, b) {
                        (Some(a), Some(b)) if a == axis => b,
                        (Some(a), Some(b)) if b == axis => a,
                        _ => continue,
                    };
                    let path = matches!(other.kind, EntKind::Arc | EntKind::Spline | EntKind::Curve)
                        || super::relations::traced_curve(sk, other);
                    match (w.word.text.as_str(), other.kind) {
                        // an axis held along a path: the frame rides along it (#398 C)
                        ("coincident", _) if path => {
                            held.guide = Some((Rail::one(other), st.id));
                        }
                        // a line is a turn's axis, unless a `path` formal was given it and the
                        // joint turns and slides by nothing about it (#880, below)
                        ("coincident", EntKind::Line) => {
                            held.line = Some(other.i());
                            held.given = on_paths.contains(&(st.id, st.path.clone()))
                                .then_some(st.id);
                        }
                        ("coincident", EntKind::Point) => held.point = Some(other.i()),
                        ("parallel", EntKind::Axis | EntKind::Line) => held.parallel = Some(other),
                        _ => {}
                    }
                }
                _ => {}
            }
        }
        let say = |diags: &mut Vec<Diag>, message: String| {
            let site = map.site_of(frame);
            diags.push(Diag::new(Code::E080, site.map(|s| s.span).unwrap_or_default(),
                                 site.map(|s| s.stmt), message));
        };
        // **a number no `fix` states is the solve's to find** (stage 5): its parameter is an
        // unknown, a column of every row reading the motion, read where it now stands
        let moved = res.moved.get(&name).cloned();
        if moved.is_some() && held.guide.is_some() {
            say(diags, format!("`{name}` rides along a path, which says where it stands: it has \
                                no value"));
            continue;
        }
        // a joint whose value is stated moves as that says (#398 D): the numbers nothing else
        // states are no unknowns, being the value's own
        if let Some(m) = &moved {
            let own = [(joint.ratio, held.ratio.is_none(), if m.advance.is_some() { 0.0 } else { 1.0 }),
                       (joint.advance, held.advance.is_none() && m.advance.is_some(), 0.0)];
            for (q, left, stands) in own {
                if left {
                    sk.params[q as usize].value = m.advance.filter(|_| q == joint.advance)
                        .unwrap_or(stands);
                    sk.params[q as usize].fixed = true;
                }
            }
            held.ratio = Some(m.ratio);
            held.advance = m.advance.or_else(|| Some(held.advance? * m.ratio));
            if let Some(why) = &m.still {
                res.still.insert(f as u32, why.clone());
            }
        }
        let free = held.ratio.is_none() || held.advance.is_none();
        let value = |q: u32| sk.params[q as usize].value;
        let (ratio, advance) = (held.ratio.unwrap_or(value(joint.ratio)),
                                held.advance.unwrap_or(value(joint.advance)));
        if !ratio.is_finite() || !advance.is_finite() {
            say(diags, format!("`{name}`'s joint needs a finite ratio and advance"));
            continue;
        }
        // a turn in a view: the axis through a point of it, square to it
        let in_view = held.point.and_then(|p| {
            let view = sk.plane_of(p)?;
            let normal = sk.frames[view].chart.as_ref()?.normal?;
            (held.parallel == Some(EntRef::new(EntKind::Axis, normal as usize))).then_some(p)
        });
        // **a frame along a path** (#398 C): its pose read off the path, turning with none of
        // its torsion (ratio 0) or all of it (1), its axis the path's tangent and no number of
        // its own — what the axis is held to states no row
        let still = held.ratio == Some(0.0) && held.advance == Some(0.0);
        let along = held.guide.take().or_else(|| {
            let line = held.line.filter(|_| still)?;
            Some((Rail::one(EntRef::line(line)), held.given?))
        });
        if let Some((guide, stmt)) = along {
            res.guides.insert(stmt);
            if held.ratio.is_none() || held.advance.is_none() || advance != 0.0 {
                say(diags, format!("`{name}` rides along a path, which says where it stands: its \
                    joint states its ratio, 0 or 1, and no advance — \
                    `std.stations.Along(f, g, up: u)`"));
                continue;
            }
            if ratio != 0.0 && ratio != 1.0 {
                say(diags, format!("`{name}` turns {} of its path's torsion: a frame along a path \
                    turns with none of it (ratio 0, the rotation-minimising frame) or all of it \
                    (ratio 1, the path's own)", crate::syntax::num(ratio)));
                continue;
            }
            let ax = sk.axes[joint.axis as usize].clone();
            let a = ax.a.into_iter().filter(|_| sk.axis_placed(joint.axis as usize));
            for q in a.collect::<Vec<_>>().into_iter().chain(ax.d) {
                sk.params[q as usize].fixed = true;
            }
            sk.motions.push(MotionE { def: MotionDef::Guided { guide, frame: f as u32,
                                                               frenet: ratio == 1.0 },
                                      name: name.clone(), class: sk.frames[f].class.clone(),
                                      numbers: None, about: false });
            let m = sk.motions.len() - 1;
            if let Some(j) = sk.frames[f].joint.as_mut() {
                j.motion = Some(m as u32);
            }
            continue;
        }
        let def = match (held.line, in_view) {
            (Some(l), _) if ratio == 0.0 && held.ratio.is_some() => {
                MotionDef::Translation { axis: l as u32, advance }
            }
            (Some(l), _) => MotionDef::Rotation { axis: l as u32, ratio, advance },
            (None, Some(_)) if advance != 0.0 || held.advance.is_none() => {
                say(diags, format!("`{name}` turns in a view about a point of it, and a turn in a \
                    view has no advance: a screw turns about a line, `f screws(a) l`"));
                continue;
            }
            (None, Some(c)) => MotionDef::Turn { centre: c as u32, ratio },
            (None, None) => MotionDef::Joint { axis: joint.axis, ratio, advance },
        };
        let numbers = free.then_some([joint.ratio, joint.advance]);
        sk.motions.push(MotionE { def, name: name.clone(), class: sk.frames[f].class.clone(),
                                  numbers, about: false });
        let m = sk.motions.len() - 1;
        if let Some(j) = sk.frames[f].joint.as_mut() {
            j.motion = Some(m as u32);
        }
        // a value written over a declared parameter drives the joint (#391 S5): minted beside it,
        // the node every reading over the roll reads
        if let Some((law, over)) = res.values.get(&f).and_then(|(text, _)| {
            Some((text.clone(), runs(sk, text).into_iter().next()?))
        }) {
            sk.motions.push(MotionE { def: MotionDef::Driven { of: m as u32, law, over },
                                      name: format!("{name} driven"),
                                      class: sk.frames[f].class.clone(), numbers: None,
                                      about: false });
        }
    }
}

/// **The parameters a joint's value runs over** (#391 S5): the declared ones its text reads, in
/// name order — the one that drives it, as `values` refuses one reading two.
fn runs(sk: &Sketch, text: &str) -> Vec<String> {
    crate::expr::parse_in(text, sk.units).map(|p| p.body.deps()).unwrap_or_default().into_iter()
        .filter(|d| sk.parameters.contains_key(d)).collect()
}

/// The node a reading of joint node `m` reads: the drive minted beside it, where its frame's value
/// drives it, else `m` itself.
fn driven(sk: &Sketch, m: usize) -> usize {
    sk.motions.iter()
        .position(|x| matches!(x.def, MotionDef::Driven { of, .. } if of as usize == m))
        .unwrap_or(m)
}

/// The joint a drive was minted beside (#391 S5), or `m` where it is no drive: what `x in f`
/// reads, at the value worked out where the drawing stands, so a row reads no law.
pub(super) fn undriven(sk: &Sketch, m: usize) -> usize {
    match sk.motions[m].def {
        MotionDef::Driven { of, .. } => of as usize,
        _ => m,
    }
}

/// **The drive a motion node reads**, through relatives and inverses: the parameter it is driven
/// by, which a relation the solve holds reads only as a point carried to a roll (#391 S5, #398 G).
pub(super) fn drive_in(sk: &Sketch, m: usize) -> Option<(String, String)> {
    read_in(sk, m, &|node| match &node.def {
        MotionDef::Driven { of, over, .. } => Some((sk.motions[*of as usize].name.clone(),
                                                    over.clone())),
        _ => None,
    })
}

/// The first node `m` reads, through relatives and inverses, that `leaf` answers for.
fn read_in(sk: &Sketch, m: usize, leaf: &dyn Fn(&MotionE) -> Option<(String, String)>)
    -> Option<(String, String)> {
    let node = sk.motions.get(m)?;
    match &node.def {
        MotionDef::Relative { source, observer } => read_in(sk, *source as usize, leaf)
            .or_else(|| read_in(sk, *observer as usize, leaf)),
        MotionDef::Inverse { of } => read_in(sk, *of as usize, leaf),
        _ => leaf(node),
    }
}

/// **A joint's value** (#391 S3): `fix(value == v) f` states how far the jointed frame `f`
/// has moved from where it is drawn, `0`, at rest, where none is stated.  `joint_values::settle`
/// has made it the instant `τ` of the shared roll the joint has moved so far at (#398 D) — turned
/// `ratio · τ` and risen `advance · τ / 360°` — and that is what is read here, an angle worked out
/// as a dimension is (the flattener settled it), so it may read a face family's running number
/// and is read again at every station, or name an unknown the solve finds.  Recorded by the frame
/// (`Resolver::values`) for what is drawn in it (`n := x in f`) to be read at, and no number the
/// `fix` holds (`holding`).  Refused: a value of anything but a jointed frame, one given twice,
/// a frame with a value riding on another, and a frame with a value something rides on — what is
/// drawn in its block stands where it is drawn, not where the value puts it, so the frame draws
/// it as `n := base in f` instead.  A value reading a declared parameter is a law of it, which
/// drives the frame (#391 S5, minted by `motions`), and reads one parameter alone.
pub(super) fn values(sk: &Sketch, res: &mut Resolver, body: &[&Statement],
                     skip: &BTreeSet<StmtId>, diags: &mut Vec<Diag>) {
    use crate::constraints::JOINT_VALUE;
    let held = sk.held_numbers();
    for st in body.iter().filter(|st| !skip.contains(&st.id)) {
        let Operation::Relation(r) = &st.kind else { continue };
        let Some(w) = r.form.written().filter(|w| w.word.text == "fix") else { continue };
        let value = w.args.iter().find_map(|a| match a {
            OpArg::Slot { key, arg: Arg::Dim { text, span } } if key.text == JOINT_VALUE => {
                Some((text.clone(), *span))
            }
            _ => None,
        });
        let Some((text, span)) = value else { continue };
        let say = |diags: &mut Vec<Diag>, code: Code, message: String| {
            diags.push(Diag::within(code, span, st.id, message));
        };
        let frame = w.ops.first().and_then(|o| res.entity(sk, o));
        let Some(f) = frame.filter(|e| e.kind == EntKind::Frame && sk.frames[e.i()].joint.is_some())
        else {
            let name = w.ops.first().map(crate::syntax::ref_text).unwrap_or_default();
            say(diags, Code::E080, format!("a value is a jointed frame's, the instant it stands \
                at: `{name}` has no joint — `f turns(r) l`, `f spins(r) o`, \
                `f slides(a) l`"));
            continue;
        };
        let name = name_of(res, f);
        if r.claim {
            say(diags, Code::E040, format!("`{name}`'s value is stated, not claimed"));
            continue;
        }
        if res.values.contains_key(&f.i()) {
            say(diags, Code::E040, format!("`{name}`'s value is given twice"));
            continue;
        }
        // an instant, whatever reads it: said once, here, rather than at every reading
        let angle = crate::flatten::value_read(&text, &held, &sk.declared, sk.units)
            .and_then(|a| a.dim.require(crate::units::Dim::ANGLE, JOINT_VALUE));
        if let Err(m) = angle {
            say(diags, Code::E103, format!("`{text}`: {m}"));
            continue;
        }
        // a drive runs over one parameter (#391 S5): the roll stands for one at a time
        let over = runs(sk, &text);
        if over.len() > 1 {
            say(diags, Code::E103, format!("`{text}` reads {}: a joint's value is driven by one \
                declared parameter, the one the roll stands for", over.iter()
                .map(|r| format!("`{r}`")).collect::<Vec<_>>().join(" and ")));
            continue;
        }
        let carriers = sk.carriers_of(&sk.frames[f.i()].rides);
        if !carriers.is_empty() {
            say(diags, Code::E080, format!("`{name}` rides on {}, and a frame with a value rides \
                on none yet (#391): its value is an instant of its own joint alone",
                path_names(res, &carriers)));
            continue;
        }
        // what rides on it stands where it is drawn, which its value would contradict
        let rides = |path: &[u32]| sk.carriers_of(path).contains(&(f.i() as u32));
        let riding = sk.rides.iter().find(|(_, path)| rides(path)).map(|(e, _)| *e)
            .or_else(|| (0..sk.frames.len()).find(|&g| rides(&sk.frames[g].rides))
                .map(EntRef::frame));
        if let Some(e) = riding {
            say(diags, Code::E080, format!("{} rides on `{name}`, which has a value: what is drawn \
                in its block stands where it is drawn, not yet where the value puts it (#391) — \
                draw a frame in it, `n := base in {name}`, and draw in that",
                match name_of(res, e) { n if n.starts_with('#') => "a point".into(),
                                        n => format!("`{n}`") }));
            continue;
        }
        res.values.insert(f.i(), (text, span));
    }
}

/// A frame's value `text` worked out where the drawing stands (`Sketch::held_numbers`), in
/// degrees: the instant a solid drawn in it is placed at (`expr::placement_value`, which places it
/// again wherever the drawing is stood).
pub(super) fn value_now(sk: &Sketch, text: &str) -> Result<f64, String> {
    crate::expr::placement_value(text, &sk.held_numbers(), &sk.declared, sk.units)
}

/// The relation a `fix` states of the numbers it holds (#391 S3): itself, or without a joint's
/// value, which holds none — `None` where the value was all it said.
pub(super) fn holding(r: &crate::ir::Relation) -> Option<Cow<'_, crate::ir::Relation>> {
    let Some(w) = r.form.written() else { return Some(Cow::Borrowed(r)) };
    let value = |a: &OpArg| matches!(a, OpArg::Slot { key, .. }
        if key.text == crate::constraints::JOINT_VALUE);
    if !w.args.iter().any(value) {
        return Some(Cow::Borrowed(r));
    }
    let mut w = w.clone();
    w.args.retain(|a| !value(a));
    if w.args.is_empty() {
        return None;
    }
    let mut out = r.clone();
    out.form = crate::syntax::RelationForm::Written(w);
    Some(Cow::Owned(out))
}

/// The instant a reading of something drawn in the frame `f` names is read at (#391 S3): its
/// value as stated, with where it was written, or the joint at rest, written nowhere — `None`
/// where `f` names no frame, which the reading refuses as it refuses any.
pub(super) fn value_of(sk: &Sketch, res: &Resolver, f: &Ref)
    -> Option<(String, crate::syntax::Span)> {
    let f = res.entity(sk, f).filter(|e| e.kind == EntKind::Frame)?;
    Some(res.values.get(&f.i()).cloned().unwrap_or_else(|| ("0deg".into(), Default::default())))
}

/// **A reading's motion** (#383): the frame named `under:` (or the turn about a line named there,
/// #748), seen from the one named `seen_from:` where one is — its node, or the relative of the two
/// (`n⁻¹·m`, minted once).  A frame seen from one with no joint is seen from the world; one with
/// no joint itself carries nothing, and is refused naming how to turn it.  `over` is the declared
/// parameter the reading runs over, where it runs over one: a frame with no joint is then where
/// the drawing puts it as that runs (#398 F, `followed`).
pub(super) fn reading(sk: &mut Sketch, res: &Resolver, under: &Ref, seen: Seen<'_>,
                      over: Option<&str>) -> Result<usize, String> {
    let source = frame_motion(sk, res, under, over)?.ok_or_else(|| {
        let name = crate::syntax::ref_text(under);
        format!("`{name}` does not move: a frame's motion is its joint, held by relations — \
                 `{name} turns(r) l`, `{name} spins(r) o`, `{name} slides(a) l` — or the \
                 drawing moves it as a declared parameter runs, read over it, `over t`")
    })?;
    let Some(g) = seen.by else { return Ok(source) };
    let Some(observer) = frame_motion(sk, res, g, over)? else { return Ok(source) };
    if seen.block && source == observer {
        return Err(still(&format!("what is `under: {}`", crate::syntax::ref_text(under)), seen.by));
    }
    Ok(relative(sk, source, observer))
}

/// Why a reading in a frame's block of what moves as the frame does is none.
fn still(what: &str, frame: Option<&Ref>) -> String {
    let f = frame.map(crate::syntax::ref_text).unwrap_or_default();
    format!("what is made in `{f}`'s block is read as `{f}` sees it, and {what} stands still \
             there: write the reading outside the block, or read what moves past `{f}`")
}

/// **The frame a reading is seen from** (#398 E): the one `seen_from:` names, or the innermost
/// frame that moves of the blocks its declaration stands in.
#[derive(Clone, Copy, Default)]
pub(super) struct Seen<'a> {
    pub by: Option<&'a Ref>,
    /// The block says it: what is made rides on it, and what it carries stands still in it.
    pub block: bool,
}

impl<'a> Seen<'a> {
    /// As `seen_from:` names it, wherever the reading is written.
    pub(super) fn from(by: Option<&'a Ref>) -> Seen<'a> {
        Seen { by, block: false }
    }
}

/// **What `d` makes is read as the frame whose block it is in sees it** (#398 E), as a point
/// drawn there is: the innermost frame of its blocks a joint moves.  `seen_from:` names the same
/// frame, or one that rides on it — a definition's own observer, the definition standing in the
/// block — and any other contradicts the block.  A frame with a value carries the drawing in its
/// block, which a reading of a motion there does not follow yet.
pub(super) fn seen<'a>(sk: &Sketch, res: &Resolver, d: &'a crate::ir::Decl)
    -> Result<Seen<'a>, String> {
    let written = d.seen_from.as_ref();
    let frame = |r: &Ref| res.lookup(r)
        .and_then(|e| super::resolve::follow_building(sk, res, e, r).ok())
        .filter(|e| e.kind == EntKind::Frame);
    let moves = d.membership.stands().iter().rev().find_map(|r| {
        let carriers = sk.carriers(frame(r)?).unwrap_or_default();
        (!carriers.is_empty()).then_some((r, carriers))
    });
    // slid a length or stood at a frame's value there is no roll the block's frame could be at: it
    // is where it is outside the block, unless the block's own value would carry it
    let rolled = !matches!(d.sweep, Some(crate::syntax::Sweep::Placed { along: true, .. }
        | crate::syntax::Sweep::Placed { at: crate::syntax::Arg::Word(_), .. }));
    let Some((block, carriers)) = moves else { return Ok(Seen::from(written)) };
    let (name, f) = (d.name.key().text.as_str(), crate::syntax::ref_text(block));
    if carriers.iter().any(|c| res.values.contains_key(&(*c as usize))) {
        return Err(format!("`{name}` reads a motion in the block of `{f}`, which has a value: a \
            value carries what is drawn there, and what a motion makes is not carried yet — make \
            it outside the block, and place it, `at {f}`"));
    }
    if !rolled {
        return Ok(Seen::default());
    }
    let Some(g) = written else { return Ok(Seen { by: Some(block), block: true }) };
    let within = frame(g).is_some_and(|e| sk.carriers(e).is_ok_and(|c| c.starts_with(&carriers)));
    if within {
        return Ok(Seen::from(written));
    }
    Err(format!("`{name}` is in `{f}`'s block, so it is read as `{f}` sees it, and `seen_from:` \
                 names `{}`: leave `seen_from:` out, or make it outside the block",
                crate::syntax::ref_text(g)))
}

/// The motion node of the frame `r` names: its joint's after the joints of the frames it rides
/// on (#383); for a frame with no joint riding on none, read over the declared parameter `over`,
/// where the drawing puts it as `over` runs (#398 F) — and `None` for a frame nothing moves.  A
/// line or an axis named where a frame would be is the turn about it (#748, `turn_about`), and a
/// reading's motion named there is itself.
pub(super) fn frame_motion(sk: &mut Sketch, res: &Resolver, r: &Ref, over: Option<&str>)
    -> Result<Option<usize>, String> {
    let e = res.lookup(r).and_then(|e| super::resolve::follow_building(sk, res, e, r).ok())
        .ok_or_else(|| format!("no such frame: `{}`", crate::syntax::ref_text(r)))?;
    // a line or an axis is the turn about it (#748), which no frame of the drawing holds
    if matches!(e.kind, EntKind::Line | EntKind::Axis) {
        return Ok(Some(turn_about(sk, res, e)));
    }
    // an envelope's or a meshing's own (`under: e.motion`), its observer in it
    if e.kind == EntKind::Motion {
        return Ok(Some(e.i()));
    }
    if e.kind != EntKind::Frame {
        return Err(format!("`{}` is {}, and a motion is read off a frame or a line it turns \
            about (`under: f`, `under: l`, `seen_from: g`)", crate::syntax::ref_text(r),
            e.kind.a()));
    }
    if let Some(m) = over.map(|o| borne(sk, res, e, o)).transpose()?.flatten() {
        return Ok(Some(m));
    }
    let carriers = sk.carriers(e).unwrap_or_default();
    carried(sk, res, &carriers)
}

/// **The motion of a path through a frame the drawing may move** (#398 F), as it was read before
/// the drawing's rows were stated: `node`, what rides — a frame, itself on the path, or a tool —
/// and the declared parameter.  Which of the path's frames the drawing moves is known once they
/// are, and the node is then made what the path is (`settle`).
#[derive(Clone, Debug)]
pub(super) struct Borne {
    node: usize,
    rides: EntRef,
    over: String,
}

/// Whether motion `m` reads a path not settled yet (`Borne`), through relatives and inverses.
pub(super) fn unsettled(sk: &Sketch, res: &Resolver, m: usize) -> bool {
    res.borne.borrow().iter().any(|b| b.node == m) || match sk.motions[m].def {
        MotionDef::Relative { source, observer } => unsettled(sk, res, source as usize)
            || unsettled(sk, res, observer as usize),
        MotionDef::Inverse { of } => unsettled(sk, res, of as usize),
        _ => false,
    }
}

/// Whether the drawing may move frame `f` as a parameter runs: it has axes, no joint, and is not
/// held outright.
fn movable(sk: &Sketch, f: u32) -> bool {
    let frame = &sk.frames[f as usize];
    frame.joint.is_none() && frame.chart.is_some() && !sk.plane_fixed(f as usize)
}

/// What rides on a path through a frame the drawing may move, read over the declared parameter
/// `over`: a motion of its own, its joints' until `settle` says what else carries it — or, the
/// path one such frame alone, that frame's (`followed`).  `None` where no frame of the path may be
/// moved, or `over` is no angle, which no roll is.
fn borne(sk: &mut Sketch, res: &Resolver, rides: EntRef, over: &str)
    -> Result<Option<usize>, String> {
    let Some(running) = sk.parameters.get(over) else { return Ok(None) };
    let angle = running.dim == crate::units::Dim::ANGLE;
    let (on, joints) = (path(sk, res, rides, None)?, carriers(sk, res, rides)?);
    let last = on.iter().rev().find(|&&f| movable(sk, f)).copied();
    let Some(last) = last else { return Ok(None) };
    if joints.is_empty() && (on.len() == 1 || !angle) {
        return Ok(followed(sk, res, last as usize, over));
    }
    if !angle {
        return Ok(None);
    }
    let known = |b: &Borne| b.rides == rides && b.over == over;
    if let Some(b) = res.borne.borrow().iter().find(|b| known(b)) {
        return Ok(Some(b.node));
    }
    let as_read = match joints.is_empty() {
        true => followed(sk, res, last as usize, over),
        false => carried(sk, res, &joints)?,
    };
    let Some(as_read) = as_read else { return Ok(None) };
    let copy = sk.motions[as_read].clone();
    sk.motions.push(copy);
    let node = sk.motions.len() - 1;
    res.borne.borrow_mut().push(Borne { node, rides, over: over.to_string() });
    Ok(Some(node))
}

/// The frames `rides` rides on, outermost first, that move it: the jointed ones, and of those with
/// no joint the ones the drawing moves (`moved`), or may where that is not known yet.
fn path(sk: &Sketch, res: &Resolver, rides: EntRef, moved: Option<&BTreeSet<u32>>)
    -> Result<Vec<u32>, String> {
    let keep = |f: u32| sk.frames[f as usize].joint.is_some()
        || movable(sk, f) && moved.is_none_or(|m| m.contains(&f));
    sk.carriers_among(rides, &keep).map_err(|(a, b)| disagree(sk, res, a, b, &keep))
}

/// The frames the drawing moves as each parameter runs, worked out once while no row is stated.
pub(super) type Moved = BTreeMap<String, BTreeSet<u32>>;

/// The frames the drawing moves as `over` runs (`followed::moves`).
fn moved(sk: &Sketch, over: &str) -> BTreeSet<u32> {
    let may: Vec<u32> = (0..sk.frames.len() as u32).filter(|&f| movable(sk, f)).collect();
    let own: Vec<Vec<u32>> = may.iter().map(|&f| {
        let c = sk.frames[f as usize].chart.as_ref().expect("movable has axes");
        let axes = [c.u, c.v].into_iter().flat_map(|a| sk.axes[a as usize].d);
        c.o.into_iter().chain(axes).collect()
    }).collect();
    let does = crate::followed::moves(sk, over, &own);
    may.into_iter().zip(does).filter(|&(_, m)| m).map(|(f, _)| f).collect()
}

/// **One leg of a path** (#398 F): a run of joints, turned about where the drawing stands, or a
/// frame the drawing moves, carried from where it stands — or, `back`, that carriage undone.
#[derive(Clone, Debug, PartialEq)]
pub(super) enum Leg {
    Joints(Vec<u32>),
    Drawn { frame: u32, back: bool },
}

impl Leg {
    fn undone(self, sk: &mut Sketch, res: &Resolver) -> Result<Option<usize>, String> {
        match self {
            Leg::Joints(f) => Ok(carried(sk, res, &f)?.map(|m| inverse(sk, m))),
            Leg::Drawn { .. } => unreachable!("a drawn leg is undone by its own `back`"),
        }
    }
}

/// **The legs of `path`**, outermost first (#398 F).  Where a frame the drawing moves stands at an
/// instant is already where the drawing puts it, whatever it rides on, so only the innermost of
/// them before a joint carries it: `[coupler, wheel]` is `C(τ)·J(τ)`, the joint's axis standing in
/// the coupler as it does where the drawing stands.  One moved within a joint's frame,
/// `[coupler, wheel, grip]`, goes from the coupler's place to its own: `C·J·C⁻¹·G`.
fn legs(sk: &Sketch, path: &[u32]) -> Vec<Leg> {
    let mut out: Vec<Leg> = Vec::new();
    let (mut at, mut to) = (None, None);
    let go = |out: &mut Vec<Leg>, at: &mut Option<u32>, to: Option<u32>| {
        if *at != to {
            out.extend(at.map(|frame| Leg::Drawn { frame, back: true }));
            out.extend(to.map(|frame| Leg::Drawn { frame, back: false }));
            *at = to;
        }
    };
    for &f in path {
        if sk.frames[f as usize].joint.is_none() {
            to = Some(f);
            continue;
        }
        go(&mut out, &mut at, to);
        match out.last_mut() {
            Some(Leg::Joints(run)) => run.push(f),
            _ => out.push(Leg::Joints(vec![f])),
        }
    }
    go(&mut out, &mut at, to);
    out
}

/// The legs of what rides as `rides` does, as the drawing's rows say `over` moves it; where they
/// say it moves no frame of a path of no joint, the innermost, which then stands still.
pub(super) fn legs_of(sk: &Sketch, res: &Resolver, rides: EntRef, over: &str, known: &mut Moved)
    -> Result<Vec<Leg>, String> {
    if !known.contains_key(over) {
        known.insert(over.to_string(), moved(sk, over));
    }
    let on = path(sk, res, rides, known.get(over))?;
    if on.is_empty() {
        let may = path(sk, res, rides, None)?;
        return Ok(legs(sk, &may.last().copied().into_iter().collect::<Vec<_>>()));
    }
    Ok(legs(sk, &on))
}

/// Whether what rides as `rides` does may be carried by the drawing as a parameter runs.
pub(super) fn may_be_borne(sk: &Sketch, res: &Resolver, rides: EntRef) -> bool {
    path(sk, res, rides, None).is_ok_and(|p| p.iter().any(|&f| movable(sk, f)))
}

/// `source` seen from `observer`, `observer⁻¹·source`, what both ride on first left out: the legs
/// of the source still to go, and the observer's to undo.
pub(super) fn parted(mut source: Vec<Leg>, mut observer: Vec<Leg>) -> (Vec<Leg>, Vec<Leg>) {
    let same = source.iter().zip(&observer).take_while(|(a, b)| a == b).count();
    (source.split_off(same), observer.split_off(same))
}

/// The motion the path `source` seen from the path `observer` is, minted: its legs chained.
/// `None` where they are one path.
fn composed(sk: &mut Sketch, res: &Resolver, source: Vec<Leg>, observer: Vec<Leg>, over: &str)
    -> Result<Option<usize>, String> {
    let (source, observer) = parted(source, observer);
    let mut nodes = Vec::new();
    for leg in observer.into_iter().rev().map(|l| (l, true)).chain(
        source.into_iter().map(|l| (l, false))) {
        nodes.extend(match leg {
            (Leg::Drawn { frame, back }, undone) => {
                let m = followed(sk, res, frame as usize, over);
                m.map(|m| if back != undone { inverse(sk, m) } else { m })
            }
            (Leg::Joints(f), false) => carried(sk, res, &f)?,
            (leg, true) => leg.undone(sk, res)?,
        });
    }
    let mut nodes = nodes.into_iter();
    let Some(mut m) = nodes.next() else { return Ok(None) };
    for n in nodes {
        let name = format!("{}·{}", sk.motions[m].name, sk.motions[n].name);
        m = sk.chain(m, n, &name)?;
    }
    Ok(Some(m))
}

/// **Each path through a frame the drawing moves made the motion it is** (#398 F), once the
/// drawing's rows are stated: what was read as its joints alone (`borne`) is its legs composed,
/// and one seen from another the two parted from what they share.  A path the parameter moves no
/// frame of is as it was read.  A relation the solve holds, a meshing and a prism's side read no
/// march, and one under such a path is refused; a profile in the plane is cut again.
pub(super) fn settle(sk: &mut Sketch, res: &Resolver, map: &SourceMap, body: &[&Statement],
                     diags: &mut Vec<Diag>) {
    settled(sk, res, map, body, diags);
    // a set that says what a sweep says, under what its motion now is (#737)
    for i in 0..sk.solids.len() {
        let crate::model::SolidDef::Region { terms, .. } = &sk.solids[i].def else { continue };
        let waited = terms.iter().any(|t| matches!(t.shape,
            crate::model::RegionShape::Swept { motion, .. }
                if unsettled(sk, res, motion as usize)));
        if let Some(def) = waited.then(|| crate::solid::defined::recognised(sk, terms)).flatten() {
            sk.solids[i].def = def;
        }
    }
}

fn settled(sk: &mut Sketch, res: &Resolver, map: &SourceMap, body: &[&Statement],
                     diags: &mut Vec<Diag>) {
    let borne = res.borne.borrow().clone();
    if borne.is_empty() {
        return;
    }
    let drawn = |l: &[Leg]| l.iter().any(|l| matches!(l, Leg::Drawn { .. }));
    let mut of: BTreeMap<usize, (Vec<Leg>, String)> = BTreeMap::new();
    let mut anew: Vec<(usize, usize)> = Vec::new();
    let mut known = Moved::new();
    for b in &borne {
        let made = legs_of(sk, res, b.rides, &b.over, &mut known).and_then(|legs| {
            if !drawn(&legs) {
                return Ok(());
            }
            let m = composed(sk, res, legs.clone(), Vec::new(), &b.over)?;
            anew.extend(m.map(|m| (b.node, m)));
            of.insert(b.node, (legs, b.over.clone()));
            Ok(())
        });
        if let Err(why) = made {
            let site = map.site_of(b.rides);
            diags.push(Diag::new(Code::E080, site.map(|s| s.span).unwrap_or_default(),
                                 site.map(|s| s.stmt), why));
        }
    }
    if of.is_empty() {
        return;
    }
    // every motion read through one, as they were read
    let mut read: BTreeSet<usize> = of.keys().copied().collect();
    loop {
        let more: Vec<usize> = sk.motions.iter().enumerate().filter(|(i, m)| !read.contains(i)
            && match m.def {
                MotionDef::Relative { source, observer } =>
                    read.contains(&(source as usize)) || read.contains(&(observer as usize)),
                MotionDef::Inverse { of } => read.contains(&(of as usize)),
                _ => false,
            }).map(|(i, _)| i).collect();
        if more.is_empty() {
            break;
        }
        read.extend(more);
    }
    // one seen from another, of the paths settled and the frames read alone
    for (i, m) in sk.motions.iter().enumerate() {
        if let MotionDef::Followed { frame, over } = &m.def {
            of.entry(i).or_insert((vec![Leg::Drawn { frame: *frame, back: false }], over.clone()));
        }
    }
    for i in 0..sk.motions.len() {
        let MotionDef::Relative { source, observer } = sk.motions[i].def else { continue };
        let (s, o) = (source as usize, observer as usize);
        let (Some((s, over)), Some((o, _))) = (of.get(&s), of.get(&o)) else { continue };
        if s.first() != o.first() {
            continue;
        }
        if let Ok(Some(m)) = composed(sk, res, s.clone(), o.clone(), over) {
            anew.push((i, m));
        }
    }
    for (node, m) in anew {
        let (def, numbers) = (sk.motions[m].def.clone(), sk.motions[m].numbers);
        (sk.motions[node].def, sk.motions[node].numbers) = (def, numbers);
    }
    let reads = |sk: &Sketch, m: usize| read.contains(&m) && followed_in(sk, m).is_some();
    let refuse = |site: Option<&super::Site>, sk: &Sketch, m: usize| {
        let (f, over) = followed_in(sk, m).expect("read as one the drawing moves");
        Diag::new(Code::E080, site.map(|s| s.span).unwrap_or_default(), site.map(|s| s.stmt),
                  crate::motion::unread_march(&f, &over))
    };
    for c in &sk.constraints {
        let m = c.args.iter().find_map(|a| match a {
            crate::constraints::Arg::Ent(e) if e.kind == EntKind::Motion => Some(e.i()),
            crate::constraints::Arg::Ent(e) if e.kind == EntKind::Envelope =>
                Some(sk.envelopes[e.i()].motion as usize),
            crate::constraints::Arg::Ent(e) if e.kind == EntKind::Curve =>
                res.profiles.get(&e.i()).map(|p| p.1),
            _ => None,
        });
        if let Some(m) = m.filter(|&m| reads(sk, m)) {
            diags.push(refuse(map.site_of_constraint(c.id), sk, m));
        }
    }
    let meshed = sk.meshings.iter().enumerate()
        .map(|(i, m)| (EntRef::new(EntKind::Meshing, i), m.motion as usize));
    let sides = res.profiles.iter().filter(|(&i, _)| sk.curves[i].extrusion)
        .map(|(&i, p)| (EntRef::new(EntKind::Curve, i), p.1));
    diags.extend(meshed.chain(sides).filter(|&(_, m)| reads(sk, m))
        .map(|(e, m)| refuse(map.site_of(e), sk, m)));
    // a profile in the plane, cut again under what its motion now is
    for (&i, &(tool, m)) in &res.profiles {
        let e = EntRef::new(EntKind::Curve, i);
        // (one that waited for the rows and was refused has said why, #70)
        if sk.curves[i].extrusion || sk.curve_ungenerated(i) || !reads(sk, m) {
            continue;
        }
        let Some(site) = map.site_of(e) else { continue };
        let decl = body.iter().find_map(|st| match &st.kind {
            Operation::Decl(d) if res.of.get(&d.name.key().text) == Some(&e) => Some(d),
            _ => None,
        });
        let Some(d) = decl else { continue };
        match super::generated::profile(sk, d, tool, m) {
            Ok(cv) => sk.curves[i] = cv,
            Err(why) => diags.push(Diag::new(Code::E080, site.span, Some(site.stmt), why)),
        }
    }
}

/// **A frame the drawing moves** (#398 F): frame `f`, with axes and no joint, read over the
/// declared parameter `over` — where the drawing followed along `over` puts it, carried from where
/// it stands (`MotionDef::Followed`, minted once).  `None` for a frame with no axes, which has no
/// pose to move, a frame held outright (`std.front`), which nothing moves, and a name the document
/// declares no parameter by.
fn followed(sk: &mut Sketch, res: &Resolver, f: usize, over: &str) -> Option<usize> {
    let frame = sk.frames.get(f)?;
    if frame.joint.is_some() || frame.chart.is_none() || !sk.parameters.contains_key(over)
        || sk.plane_fixed(f) {
        return None;
    }
    let found = sk.motions.iter().position(|m| matches!(&m.def,
        MotionDef::Followed { frame, over: o } if *frame as usize == f && o == over));
    if let Some(i) = found {
        return Some(i);
    }
    let name = name_of(res, EntRef::frame(f));
    let class = sk.frames[f].class.clone();
    sk.motions.push(MotionE { def: MotionDef::Followed { frame: f as u32, over: over.to_string() },
                              name, class, numbers: None, about: false });
    Some(sk.motions.len() - 1)
}

/// The declared parameter a reading over an interval names, where it names one (`over t`): what
/// a frame the drawing moves is read over (#398 F).
pub(super) fn declared(over: Option<&crate::syntax::RunsOver>) -> Option<&str> {
    over.filter(|o| o.declared).map(|o| o.name.text.as_str())
}

/// The declared parameter a declaration's reading over an interval names, where it names one.
pub(super) fn declared_of(d: &crate::ir::Decl) -> Option<&str> {
    declared(d.angular_span.as_ref().and_then(|s| s.over.as_ref()))
}

/// The one parameter declared where a reading at an instant (`x at(under: f) τ`) stands, `st`:
/// it names none, and reads a frame the drawing moves over that one (#398 F).  Of the innermost
/// instance around it whose body declares any, else of the document; another instance's own
/// (`cup.v`) is none of its.
pub(super) fn sole(sk: &Sketch, map: &SourceMap, st: &Statement) -> Option<String> {
    if sk.parameters.is_empty() {
        return None;
    }
    let mut bodies: Vec<_> = map.instances.iter()
        .filter(|i| i.drawn && st.path.starts_with(&i.path.0)).collect();
    bodies.sort_by_key(|i| std::cmp::Reverse(i.path.0.len()));
    for body in bodies.iter().map(|i| i.prefix.as_str()).chain([""]) {
        let mut names = sk.parameters.keys()
            .filter(|n| n.strip_prefix(body).is_some_and(crate::syntax::is_name));
        match (names.next(), names.next()) {
            (Some(n), None) => return Some(n.clone()),
            (None, _) => {}
            _ => return None,
        }
    }
    None
}

/// **A frame the drawing moves a motion node reads**, through relatives and inverses: the
/// parameter it is read over, which a reading over the roll reads as an angle (#398 F).
pub(super) fn followed_in(sk: &Sketch, m: usize) -> Option<(String, String)> {
    read_in(sk, m, &|node| match &node.def {
        MotionDef::Followed { over, .. } => Some((node.name.clone(), over.clone())),
        _ => None,
    })
}

/// **The motion of a path of carriers** (#383): their joints chained, outermost first —
/// `outer(τ)·inner(τ)`, `Sketch::chain`, each pair minted once — `None` for the world.
///
/// A joint whose value is stated and says no movement as the roll runs is refused (#398 D): it is
/// read at its value alone, by `x in f` (`at_value`).
pub(super) fn carried(sk: &mut Sketch, res: &Resolver, carriers: &[u32])
    -> Result<Option<usize>, String> {
    if let Some((f, why)) = carriers.iter().find_map(|f| Some((f, res.still.get(f)?))) {
        let name = name_of(res, EntRef::frame(*f as usize));
        return Err(format!("{why}: state `{name}`'s value over a declared parameter, or over a \
                            joint that moves, or read what is drawn in it, `n := x at {name}`"));
    }
    chained(sk, carriers)
}

/// The motion of the frame `f` names as `x in f` reads it, at the instant its value is: whether
/// or not it moves as the roll runs.
pub(super) fn at_value(sk: &mut Sketch, res: &Resolver, f: &Ref) -> Result<usize, String> {
    let still = res.entity(sk, f).filter(|e| e.kind == EntKind::Frame
        && res.still.contains_key(&(e.i() as u32)));
    match still {
        // a frame with a value rides on none
        Some(e) => chained(sk, &[e.i() as u32])?
            .ok_or_else(|| format!("no such frame: `{}`", crate::syntax::ref_text(f))),
        None => reading(sk, res, f, Seen::default(), None),
    }
}

fn chained(sk: &mut Sketch, carriers: &[u32]) -> Result<Option<usize>, String> {
    // a driven joint's readings read its drive (#391 S5)
    let nodes: Vec<usize> = carriers.iter()
        .filter_map(|&f| sk.frames.get(f as usize)?.joint.as_ref()?.motion)
        .map(|m| driven(sk, m as usize)).collect();
    let Some((&first, rest)) = nodes.split_first() else { return Ok(None) };
    let mut m = first;
    for &n in rest {
        let name = format!("{}·{}", sk.motions[m].name, sk.motions[n].name);
        m = match sk.motions.iter().position(|x| x.name == name) {
            Some(i) => i,
            None => sk.chain(m, n, &name)?,
        };
    }
    Ok(Some(m))
}

/// The inverse of motion node `m`, minted the first time a reading asks for it: what a frame at
/// rest sees of the world from one that moves.
pub(super) fn inverse(sk: &mut Sketch, m: usize) -> usize {
    let of = m as u32;
    let found = sk.motions.iter()
        .position(|x| matches!(x.def, MotionDef::Inverse { of: o } if o == of));
    if let Some(i) = found {
        return i;
    }
    let name = format!("{}⁻", sk.motions[m].name);
    sk.motions.push(MotionE { def: MotionDef::Inverse { of }, name, class: Default::default(),
                              numbers: None, about: false });
    sk.motions.len() - 1
}

/// **The turn about line (or axis) `l`** (#748), a radian a radian of the roll, minted the first
/// time a reading names `l` where a frame would be (`under: l`, `seen_from: l`): a rotation about
/// a drawn line, a joint about an axis, holding nothing — no frame, so no unknown.  Found again by
/// what it is (`MotionE::about`), named as the line is.
fn turn_about(sk: &mut Sketch, res: &Resolver, l: EntRef) -> usize {
    let axis = l.i() as u32;
    let def = match l.kind {
        EntKind::Line => MotionDef::Rotation { axis, ratio: 1.0, advance: 0.0 },
        _ => MotionDef::Joint { axis, ratio: 1.0, advance: 0.0 },
    };
    about(sk, res, l, def)
}

/// The motion `def` about or along `l`, which no frame holds: the one there is, or minted.
fn about(sk: &mut Sketch, res: &Resolver, l: EntRef, def: MotionDef) -> usize {
    if let Some(i) = sk.motions.iter().position(|m| m.about && m.def == def) {
        return i;
    }
    sk.motions.push(MotionE { def, name: name_of(res, l), class: Default::default(),
                              numbers: None, about: true });
    sk.motions.len() - 1
}

/// **The slide along a line or an axis** (#1056), `x at(along: l) d`: the unit of length the
/// drawing is in for a degree of the roll, minted once per line beside the turn about it
/// (`turn_about`) and found again as that is, by what it is; it holds nothing, so it is no
/// unknown.  What stands at `d` along `l` is what stands at the roll `slid` makes of `d`.
pub(super) fn slide(sk: &mut Sketch, res: &Resolver, l: &Ref) -> Result<usize, String> {
    let written = crate::syntax::ref_text(l);
    let e = res.lookup(l).and_then(|e| super::resolve::follow_building(sk, res, e, l).ok())
        .ok_or_else(|| format!("no such line: `{written}`"))?;
    let axis = e.i() as u32;
    let def = match e.kind {
        EntKind::Line => MotionDef::Translation { axis, advance: 360.0 },
        EntKind::Axis => MotionDef::Joint { axis, ratio: 0.0, advance: 360.0 },
        k => return Err(format!("`{written}` is {}, and a slide is along a line or an axis, \
            `at(along: std.z) d`", k.a())),
    };
    Ok(about(sk, res, e, def))
}

/// The length `text` a slide along `l` is by, as the roll of `slide`'s motion: a degree for each
/// of the drawing's units, stated so in units, since `text` may be written over an unknown.
pub(super) fn slid(sk: &Sketch, l: &Ref, text: &str) -> Result<String, String> {
    let length = crate::units::Dim::LENGTH;
    let env = std::collections::BTreeMap::new();
    if let Ok(v) = crate::flatten::value_read(text, &env, &sk.declared, sk.units) {
        if !v.dim.fits(length) {
            return Err(format!("`at(along: {})` takes a length, and `{}` is {}",
                               crate::syntax::ref_text(l), text.trim(), v.dim.name()));
        }
        // a plain number is in the drawing's unit, as a length is
        if v.dim != length {
            let (t, unit) = (text.trim(), sk.units.name());
            let length = match t.parse::<f64>() {
                Ok(_) => format!("{t}{unit}"),
                Err(_) => format!("({t})*1{unit}"),
            };
            return Ok(crate::syntax::slide_roll(&length, unit));
        }
    }
    Ok(crate::syntax::slide_roll(text.trim(), sk.units.name()))
}

/// A name for `e` in a refusal: the document's, where the resolver has one.
pub(super) fn name_of(res: &Resolver, e: EntRef) -> String {
    res.of.iter().find(|(k, v)| **v == e && !k.starts_with('#')).map(|(k, _)| k.clone())
        .unwrap_or_else(|| entity_name(e))
}

/// The jointed frames `e` rides on, outermost first, or why its parts ride on different ones.
pub(super) fn carriers(sk: &Sketch, res: &Resolver, e: EntRef) -> Result<Vec<u32>, String> {
    sk.carriers(e).map_err(|(a, b)| disagree(sk, res, a, b,
                                             &|f| sk.frames[f as usize].joint.is_some()))
}

/// Why `a` and `b`, parts of one thing, are carried by no one motion: they ride on different ones
/// of the frames `keep` keeps.
fn disagree(sk: &Sketch, res: &Resolver, a: EntRef, b: EntRef, keep: &dyn Fn(u32) -> bool)
    -> String {
    let on = |x: EntRef| {
        let path = sk.carriers_among(x, keep).unwrap_or_default();
        if path.is_empty() { "on nothing".to_string() }
        else { format!("on {}", path_names(res, &path)) }
    };
    format!("`{}` rides {} and `{}` {}: what one reading carries rides on one path of frames",
            name_of(res, a), on(a), name_of(res, b), on(b))
}

/// The frames of `path` named for a refusal, outermost first: "`f` in `g`".
fn path_names(res: &Resolver, path: &[u32]) -> String {
    let frames: Vec<String> = path.iter()
        .map(|&f| format!("`{}`", name_of(res, EntRef::frame(f as usize)))).collect();
    frames.join(" in ")
}

/// **A reading over a declared parameter in the block of a frame with axes and no joint, held
/// nowhere** — one the drawing may move as the parameter runs (#398 F) — naming no observer: what
/// it made, that frame and the parameter.  Whether the frame moves is the march's to say, so it is
/// judged after the solve (`solid_diagnostics`); a reading is not seen from one by its block yet.
pub(super) fn unseen(sk: &Sketch, res: &Resolver, map: &SourceMap, st: &Statement,
                     d: &crate::ir::Decl) -> Option<(EntRef, (usize, String))> {
    use crate::syntax::Sweep;
    if sk.parameters.is_empty() || d.membership.stands().is_empty() || d.seen_from.is_some()
        || seen(sk, res, d).map_or(true, |s| s.by.is_some()) {
        return None;
    }
    let made = *res.of.get(&d.name.key().text)?;
    let over = match &d.sweep {
        // a face swept as the parameter runs is a family of the drawing's own, read under none
        Some(Sweep::Swept { .. }) if !matches!(sk.solids.get(made.i())?.def,
            crate::model::SolidDef::Swept { .. }) => return None,
        Some(Sweep::Swept { over, .. }) => declared(Some(over))?.to_string(),
        Some(Sweep::Placed { at: crate::syntax::Arg::Word(_), .. }
             | Sweep::Placed { along: true, .. }) => return None,
        Some(Sweep::Placed { .. }) => sole(sk, map, st)?,
        Some(_) => return None,
        None => declared_of(d)?.to_string(),
    };
    let f = d.membership.stands().iter().rev().find_map(|r| {
        let e = super::resolve::follow_building(sk, res, res.lookup(r)?, r).ok()?;
        (e.kind == EntKind::Frame && sk.frames[e.i()].chart.is_some()
            && !sk.plane_fixed(e.i())).then_some(e.i())
    })?;
    Some((made, (f, over)))
}

/// Motion node `source` seen from `observer`: the relative of the two, `source` alone where the
/// observer rests, the observer's inverse where the source rests, and `None` where both do.
pub(super) fn seen_by(sk: &mut Sketch, source: Option<usize>, observer: Option<usize>)
    -> Option<usize> {
    match (source, observer) {
        (Some(s), Some(o)) => Some(relative(sk, s, o)),
        (Some(s), None) => Some(s),
        (None, Some(o)) => Some(inverse(sk, o)),
        (None, None) => None,
    }
}

/// The motion of what `e` rides on, its joints', and of a frame the drawing may move besides them
/// (#398 F): `None` where it rides on no joint.
fn ridden(sk: &mut Sketch, res: &Resolver, e: EntRef, over: Option<&str>)
    -> Result<Option<usize>, String> {
    let joints = carriers(sk, res, e)?;
    if let Some(o) = over.filter(|_| !joints.is_empty()) {
        if let Some(m) = borne(sk, res, e, o)? {
            return Ok(Some(m));
        }
    }
    carried(sk, res, &joints)
}

/// **A reading that leaves `under:` out** (#383): the motion of what `tool` rides on, seen from
/// the frame `seen_from` names where it names one — `Ok(None)` where `tool` rides on nothing,
/// which such a reading cannot carry.
///
/// In a frame's block, what rests in the world moves past it — a tool that stands while the blank
/// turns — and what rides as the frame does stands still, which is no reading.
pub(super) fn riding(sk: &mut Sketch, res: &Resolver, tool: EntRef, seen: Seen<'_>,
                     over: Option<&str>) -> Result<Option<usize>, String> {
    let source = ridden(sk, res, tool, over)?;
    if source.is_none() && !seen.block {
        return Ok(None);
    }
    let observer = match seen.by {
        Some(g) => frame_motion(sk, res, g, over)?,
        None => None,
    };
    if seen.block && source == observer {
        return Err(still(&format!("`{}`", name_of(res, tool)), seen.by));
    }
    Ok(seen_by(sk, source, observer))
}

/// **Two flanks meshing, read on their frames** (#383): the second's frames seen from the
/// first's — or from the frame `seen_from` names — where the meshing leaves `under:` out.
pub(super) fn meshing(sk: &mut Sketch, res: &Resolver, first: EntRef, second: EntRef,
                      seen: Seen<'_>, over: Option<&str>) -> Result<usize, String> {
    let source = ridden(sk, res, second, over)?.ok_or_else(|| format!("`{}` rides on no frame that moves: \
        a meshing names its second flank's frame `under:`, or the flank is drawn in it",
        name_of(res, second)))?;
    let own = |sk: &mut Sketch| ridden(sk, res, first, over);
    let observer = match seen.by {
        Some(g) => frame_motion(sk, res, g, over)?,
        None => own(sk)?,
    };
    if seen.block && own(sk)? != observer {
        let f = seen.by.map(crate::syntax::ref_text).unwrap_or_default();
        return Err(format!("a meshing is read as its first flank's frame sees the second, and \
            `{}` does not ride on `{f}`, whose block this is in", name_of(res, first)));
    }
    Ok(seen_by(sk, Some(source), observer).unwrap_or(source))
}

/// **What a reading of `tool` is under** (#383): the frame `under` names, seen from the one
/// `seen_from` names (refused where `tool` rides already), or with `under:` left out what `tool`
/// rides on — refused where it rides on nothing that moves.
pub(super) fn reading_of(sk: &mut Sketch, res: &Resolver, tool: Option<EntRef>,
                         under: Option<&Ref>, seen: Seen<'_>, over: Option<&str>)
    -> Result<usize, String> {
    let m = read_under(sk, res, tool, under, seen, over)?;
    // the roll is an angle, and a drive (#391 S5) or a frame the drawing moves (#398 F) read over
    // it runs over one
    let what = |sk: &Sketch, over: &str| {
        match sk.parameters.get(over).map(|p| p.dim) {
            Some(crate::units::Dim::ANGLE) => None,
            dim => Some(dim.map_or("no parameter".into(), |d| format!("a {}", d.name()))),
        }
    };
    if let Some((f, over)) = drive_in(sk, m) {
        if let Some(dim) = what(sk, &over) {
            return Err(format!("`{f}` is driven by `{over}`, {dim}, and a reading over the roll \
                runs over an angle: draw in it, `n := x in {f}`, to follow it along `{over}`"));
        }
    }
    if let Some((f, over)) = followed_in(sk, m) {
        if let Some(dim) = what(sk, &over) {
            return Err(format!("`{f}` stands where the drawing puts it as `{over}` runs, {dim}, \
                and a reading over the roll runs over an angle"));
        }
    }
    Ok(m)
}

/// `reading_of`, whatever the number read over is: the caller says what it may be.
pub(super) fn read_under(sk: &mut Sketch, res: &Resolver, tool: Option<EntRef>,
                         under: Option<&Ref>, seen: Seen<'_>, over: Option<&str>)
    -> Result<usize, String> {
    let Some(tool) = tool else {
        return match under {
            Some(u) => reading(sk, res, u, seen, over),
            None => Err("a reading names the frame it is under, `under: f`".into()),
        };
    };
    match under {
        Some(u) => match under_riding(sk, res, tool) {
            Some(why) => Err(why),
            None => reading(sk, res, u, seen, over),
        },
        None => riding(sk, res, tool, seen, over)?.ok_or_else(|| format!(
            "`{}` rides on no frame that moves: a reading of it names one, `under: f`, or it is \
             drawn `in` the frame that carries it", name_of(res, tool))),
    }
}

/// **`under:` names the frame of an operand that rides on none** (#383): one drawn riding already
/// is read where it rides, its `under:` left out — what a reading made rides on its observer and
/// may be read under another frame.  Why, for `tool` riding.
pub(super) fn under_riding(sk: &Sketch, res: &Resolver, tool: EntRef) -> Option<String> {
    let path = sk.drawn_carriers(tool).ok().filter(|p| !p.is_empty())?;
    Some(format!("`{}` rides on {} already: a reading of it leaves `under:` out, and `under:` \
                  names the frame of what rides on none", name_of(res, tool),
                 path_names(res, &path)))
}

/// The relative of motion nodes `source` seen from `observer`, `observer⁻¹·source`, minted the
/// first time a reading asks for it.
pub(super) fn relative(sk: &mut Sketch, source: usize, observer: usize) -> usize {
    let (s, o) = (source as u32, observer as u32);
    let found = sk.motions.iter().position(|m| matches!(m.def,
        MotionDef::Relative { source, observer } if source == s && observer == o));
    if let Some(i) = found {
        return i;
    }
    let name = format!("{} seen from {}", sk.motions[source].name, sk.motions[observer].name);
    sk.motions.push(MotionE { def: MotionDef::Relative { source: s, observer: o }, name,
                              class: Default::default(), numbers: None, about: false });
    sk.motions.len() - 1
}
