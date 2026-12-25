//! Planar envelopes: `cut := envelope(tool over t in (a, b), under: m)` over a tool of the sheet
//! and a planar motion, compiled to a curve of the drawing (`generate.rs`, spec §6.15.1).
//!
//! Built once every primitive and motion is, beside the curves and before any constraint, since
//! a contact names the curve.  An envelope of a spatial operand (a surface) is the spatial one
//! (§6.15), left to `envelopes` after the solve: the operand's stratum is what tells them apart.
use super::{resolve::{follow_building, Resolver}, Code, Diag, Made, SourceMap};
use crate::generate::{Generated, Op, Tool, ToolBody};
use crate::ir::{Decl, Kid, Operation, Statement};
use crate::model::{CurveBody, CurveDef, CurveE, EntKind, EntRef, Home, MotionDef, Sketch};
use crate::syntax::StmtId;
use std::collections::BTreeSet;

/// What a tool of the sheet cuts as.
fn tool_of(sk: &Sketch, e: EntRef) -> Result<Tool, String> {
    Ok(match e.kind {
        EntKind::Point => Tool::Point,
        EntKind::Line => Tool::Line,
        EntKind::Circle => Tool::Circle,
        EntKind::Arc => Tool::Arc,
        EntKind::Spline => {
            corner(&sk.splines[e.i()])?;
            Tool::Spline
        }
        EntKind::Curve => match &sk.curve_defs[sk.curves[e.i()].def as usize].body {
            CurveBody::Exprs { .. } => Tool::Curve,
            // a profile cut by a line, circle, arc or point: exact to the third order, so what it
            // cuts in turn is exact to the second
            CurveBody::Envelope(g) if g.tool().is_some_and(Tool::analytic) => Tool::Envelope,
            CurveBody::Envelope(_) => return Err("a generated curve cuts in its turn only when its own \
                                                  tool is a point, line, circle or arc".into()),
            // a component's point, or a point of the drawing followed along a parameter once lowered
            CurveBody::Trace(l) | CurveBody::Followed(Some(l)) => {
                if let Some(kernel) = l.without_form() {
                    return Err(format!("a traced curve cuts by its second derivative, and it is traced \
                                        through a `{kernel}`, whose is not written"));
                }
                Tool::Traced
            }
            CurveBody::Extremal(_) => return Err("a tool curve is one written as a computed point or \
                                                  generated; a free curve cannot cut".into()),
            CurveBody::Followed(None) => return Err("the point it traces is followed by nothing yet".into()),
            CurveBody::Developed(_) => return Err("a tool curve is one written as a computed point or \
                generated; a panel's rail laid flat cannot cut".into()),
        },
        k => return Err(format!("{} cannot cut a profile in the plane", k.a())),
    })
}

/// A spline whose own knots put a corner in it is no tool (#70): a knot written three times or more
/// inside its interval, where it has no one direction to be cut along.
fn corner(s: &crate::model::SplineE) -> Result<(), String> {
    use crate::curve::DEGREE;
    let inside = &s.knots[DEGREE + 1..s.ctrl.len()];
    let ends = (s.knots[DEGREE], s.knots[s.ctrl.len()]);
    match inside.windows(DEGREE).find(|w| w[0] == w[DEGREE - 1] && w[0] > ends.0 && w[0] < ends.1) {
        Some(w) => Err(format!("the spline has a corner at its knot {}, written {DEGREE} times or more: a \
                                corner cuts as a point, so cut with the spline either side of it and with \
                                the point", w[0])),
        None => Ok(()),
    }
}

/// A step of the motion program before its columns are placed: which argument or value each
/// number is read from, and which of the program's laws drives it (#398 G).
enum Step {
    Turn { centre: usize, ratio: usize, law: Option<usize> },
    Slide { line: usize, advance: usize, law: Option<usize> },
    Relative,
    /// A frame the drawing moves (#398 F): motion node `motion`, whose table is attached after the
    /// solve, or its inverse where `back`.
    Table { motion: usize, back: bool },
}

/// What a motion compiles to: its steps, the geometry it is written over (`args`), its numbers
/// (`values`), the laws its driven steps read, and its shape (for the definition's key).
#[derive(Default)]
struct Program {
    steps: Vec<Step>,
    args: Vec<EntRef>,
    values: Vec<f64>,
    laws: Vec<crate::motion::Law>,
    shape: String,
}

/// The motion as a postfix program, appended to `p`.
fn program(sk: &Sketch, m: usize, p: &mut Program, depth: usize) -> Result<(), String> {
    program_signed(sk, m, false, p, depth)
}

/// `program`, or the program of the motion's inverse where `inverse`: a turn and a slide run
/// back (their numbers negated, so the key's values say it and the shape need not), and a
/// relative `O⁻¹·S` undone as `S⁻¹·O`, its sides swapped.  A drive (#398 G) is its joint's step
/// standing at the law's value of the roll, so a driven joint's inverse runs its law back.
fn program_signed(sk: &Sketch, m: usize, inverse: bool, p: &mut Program, depth: usize)
    -> Result<(), String> {
    let sign = if inverse { -1.0 } else { 1.0 };
    if depth > 16 {
        return Err("a planar motion nests too deeply".into());
    }
    let me = sk.motions.get(m).ok_or("no such motion")?;
    // a profile in the plane is generated over its motion's numbers as constants of its tape
    if me.numbers.is_some() {
        return Err(format!("`{}`'s numbers are found by the solve, and a profile in the plane is \
                            generated over stated ones: state its ratio and advance", me.name));
    }
    match me.def {
        MotionDef::Turn { centre, ratio } => {
            p.args.push(EntRef::point(centre as usize));
            p.steps.push(Step::Turn { centre: p.args.len() - 1, ratio: p.values.len(), law: None });
            p.values.push(sign * ratio);
            p.shape.push('T');
        }
        MotionDef::Translation { axis, advance } => {
            p.args.push(EntRef::line(axis as usize));
            p.steps.push(Step::Slide { line: p.args.len() - 1, advance: p.values.len(), law: None });
            p.values.push(sign * advance);
            p.shape.push('S');
        }
        MotionDef::Relative { source, observer } => {
            let (first, second) = if inverse { (observer, source) } else { (source, observer) };
            p.shape.push('(');
            program_signed(sk, first as usize, false, p, depth + 1)?;
            program_signed(sk, second as usize, false, p, depth + 1)?;
            p.steps.push(Step::Relative);
            p.shape.push(')');
        }
        MotionDef::Inverse { of } => {
            program_signed(sk, of as usize, !inverse, p, depth + 1)?;
        }
        // a joint driven by its frame's value (#398 G): the joint's own step, standing at the
        // law's value of the roll, the law carried in the profile's constants
        MotionDef::Driven { of, ref law, ref over } => {
            let carried = crate::motion::Law::carried(sk, law, over)
                .map_err(|m| format!("`{}`: {m}", me.name))?;
            let n = p.steps.len();
            program_signed(sk, of as usize, inverse, p, depth + 1)?;
            let k = p.laws.len();
            match p.steps.get_mut(n..) {
                Some([Step::Turn { law, .. } | Step::Slide { law, .. }]) => *law = Some(k),
                _ => return Err(format!("`{}` drives no turn or slide", me.name)),
            }
            p.shape.push_str(&format!("D[{law}@{:?}]", carried.drive().x));
            p.laws.push(carried);
        }
        MotionDef::Guided { .. } => {
            return Err(format!("`{}` rides along a path, its frame read off the path after the \
                solve: a profile in the sheet is generated under joints at a constant rate",
                me.name))
        }
        // a frame the drawing moves, read off the march after the solve (#398 F): run back, its
        // inverse's node
        MotionDef::Followed { .. } => {
            p.steps.push(Step::Table { motion: m, back: inverse });
            p.shape.push_str(&format!("F{m}{}", if inverse { "⁻" } else { "" }));
        }
        MotionDef::Joint { .. } => {
            return Err(format!("`{}`'s joint turns about an axis no centre of a view holds: a tool \
                                of the sheet is carried by a turn in its view, `f spins(r) \
                                o`, or a slide along a drawn line, `f slides(a) l`", me.name))
        }
        MotionDef::Rotation { .. } => {
            return Err(format!("`{}` turns about a line in space: a tool of the sheet is carried \
                                by a turn about a point of its view (a surface's envelope is \
                                the spatial one)", me.name))
        }
    }
    Ok(())
}

/// The curve a tool of the sheet cuts under motion `motion`, over the rolls and on the side the
/// envelope's declaration `d` states.
pub(super) fn profile(sk: &mut Sketch, d: &Decl, tool: EntRef, motion: usize)
    -> Result<CurveE, String> {
    let kind = tool_of(sk, tool)?;
    let span = d.angular_span.as_ref().ok_or("an envelope runs over an interval of the roll")?;
    let (from, to) = (super::bound_angle(sk, &span.from, "envelope roll")?,
                      super::bound_angle(sk, &span.to, "envelope roll")?);
    if from >= to {
        return Err("an envelope needs increasing rolls".into());
    }
    let side = match span.side.as_ref().map(|n| n.text.as_str()) {
        None | Some("near") => 1.0,
        Some("far") => -1.0,
        Some(w) => return Err(format!("`side: {w}` — an envelope's side is `near` or `far` of the instant centre")),
    };
    let mut p = Program { args: vec![tool], ..Program::default() };
    program(sk, motion, &mut p, 0)?;
    // a driven step reads its law from below at the profile's last roll (`generate::run`)
    if !p.laws.is_empty() {
        p.values.push(to);
    }
    let end = p.values.len().saturating_sub(1);
    let Program { steps, args: named, values, laws, shape } = p;
    // where each argument's columns start in `[t, θ…, values…]` — a centre the tool is
    // already written over (a generated tool's own pinion) is read where it already is,
    // not given a second column
    let mut cols: Vec<u32> = Vec::new();
    let (mut args, mut at) = (Vec::new(), Vec::with_capacity(named.len()));
    for &a in &named {
        let ps = sk.entity_params(a);
        let found = (0..(cols.len() + 1).saturating_sub(ps.len()))
            .find(|&k| !ps.is_empty() && cols[k..].starts_with(&ps));
        match found {
            Some(k) if !args.is_empty() => at.push(1 + k),
            _ => {
                at.push(1 + cols.len());
                cols.extend(&ps);
                args.push(a);
            }
        }
    }
    let n_theta = cols.len();
    if 1 + n_theta > crate::generate::WIDE || 1 + n_theta + values.len() > crate::generate::WIDE_OUTER {
        return Err(format!("an envelope is written over at most {} coordinates; this tool \
                            and motion are over {n_theta}", crate::generate::WIDE - 1));
    }
    let value = |i: usize| 1 + n_theta + i;
    let ops: Vec<Op> = steps.iter().map(|s| match *s {
        Step::Turn { centre, ratio, law } => Op::Turn { centre: at[centre], ratio: value(ratio), law },
        Step::Slide { line, advance, law } => Op::Slide { line: at[line], advance: value(advance), law },
        Step::Relative => Op::Relative,
        Step::Table { motion, back } => Op::Table { motion, back },
    }).collect();
    // a curve or generated tool carries its own constants and interval, so its curve is
    // its own: definitions are shared only between analytic tools
    let tool_body = match kind {
        Tool::Curve | Tool::Envelope | Tool::Traced => {
            let cv = &sk.curves[tool.i()];
            let (a, b) = sk.curve_domain(tool.i());
            let domain = (a.min(b), a.max(b));
            let n_theta = sk.entity_params(tool).len();
            match &sk.curve_defs[cv.def as usize].body {
                CurveBody::Exprs { x, y } =>
                    ToolBody::Curve { n_theta, x: &x.flat, y: &y.flat, values: &cv.values, domain },
                // a generated tool is read at a tape's width (`generate::tool`)
                CurveBody::Envelope(_) if 1 + n_theta + cv.values.len() > crate::generate::OUTER_MAX => {
                    return Err(format!("a generated curve cuts in its turn over at most {} coordinates and \
                                        numbers; this one is over {}", crate::generate::OUTER_MAX - 1,
                                       n_theta + cv.values.len()));
                }
                CurveBody::Envelope(g) => ToolBody::Envelope {
                    n_theta, flat: &g.flat, values: &cv.values, anchor: sk.curve_home(tool.i()), domain,
                },
                CurveBody::Trace(l) | CurveBody::Followed(Some(l)) =>
                    ToolBody::Traced { n_theta, flat: &l.flat, values: &cv.values, domain, n_q: l.n_q() },
                CurveBody::Extremal(_) | CurveBody::Followed(None)
                | CurveBody::Developed(_) => {
                    unreachable!("refused by tool_of")
                }
            }
        }
        Tool::Spline => {
            let s = &sk.splines[tool.i()];
            ToolBody::Spline { knots: &s.knots, weights: s.weights.as_deref(),
                               closed: crate::generate::closes(&s.ctrl, &s.knots, s.weights.as_deref()) }
        }
        _ => ToolBody::None,
    };
    let drives: Vec<_> = laws.iter().map(crate::motion::Law::drive).collect();
    let generated = Generated::new(n_theta, kind, side, &ops, &drives, value(end), tool_body);
    let mut key = format!("envelope:{kind:?}:{shape}:{side}");
    // and named by what it holds, since a sketch pasted into another finds a definition by its name
    if !kind.analytic() {
        let mark = generated.flat.iter().fold(0xcbf2_9ce4_8422_2325_u64,
                                              |h, v| (h ^ v.to_bits()).wrapping_mul(0x0100_0000_01b3));
        key += &format!(":{mark:016x}");
    }
    let shared = kind.analytic().then(|| sk.curve_defs.iter().position(|x| x.name == key)).flatten();
    let def = match shared {
        Some(i) => i,
        None => {
            let mut vars = vec!["t".to_string()];
            vars.extend((0..n_theta).map(|k| format!("θ{k}")));
            vars.extend((0..values.len()).map(|k| format!("v{k}")));
            sk.curve_defs.push(CurveDef {
                name: key,
                component: "envelope".into(),
                port: d.name.key().text.clone(),
                formals: args.iter().enumerate().map(|(k, a)| (format!("a{k}"), a.kind)).collect(),
                columns: Vec::new(),
                values: (0..values.len()).map(|k| format!("v{k}")).collect(),
                param: "t".into(),
                turns: true,
                vars,
                body: CurveBody::Envelope(generated),
                pose_of: Vec::new(),
                home: false,
            });
            sk.curve_defs.len() - 1
        }
    };
    Ok(CurveE {
        def: def as u32,
        args,
        unknowns: Vec::new(),
        values,
        // the shared roll, over the interval the reading states (degrees)
        over: crate::model::Running::new(span.running(), crate::units::Dim::ANGLE, from, to),
        home: Home::At(from),
        pose: Vec::new(),
        class: d.class.clone(),
        trim: None,
        extrusion: false,
        length: None,
        turns: None,
        pegs: Vec::new(),
        slides: Vec::new(),
    })
}

/// **A profile declared before what cuts it can be read** (#70), and generated once it can (`late`):
/// curve `curve`, cut by `tool` under `motion`, as the statement at `at` in the body says.
pub(super) struct Late {
    pub curve: usize,
    pub tool: EntRef,
    motion: usize,
    pub at: usize,
}

/// Whether what `tool` is written over is known only once the drawing's rows are stated: a point
/// followed along a parameter, lowered then (`followed::lower`), a curve over a number left unknown,
/// allocated then (`expr::evaluate`), and a profile cut by either.
fn waits(sk: &Sketch, tool: EntRef) -> bool {
    tool.kind == EntKind::Curve && (sk.curve_followed(tool.i()) || sk.curve_ungenerated(tool.i())
        || !sk.curves[tool.i()].unknowns.is_empty())
}

/// The curve a waiting profile stands as until it is generated: its name, its rolls and what cuts it,
/// under a definition of its own.
fn waiting(sk: &mut Sketch, d: &Decl, tool: EntRef) -> Result<CurveE, String> {
    let span = d.angular_span.as_ref().ok_or("an envelope runs over an interval of the roll")?;
    let (from, to) = (super::bound_angle(sk, &span.from, "envelope roll")?,
                      super::bound_angle(sk, &span.to, "envelope roll")?);
    sk.curve_defs.push(CurveDef {
        name: format!("envelope:waiting:{}", sk.curves.len()),
        component: "envelope".into(),
        port: d.name.key().text.clone(),
        formals: vec![("a0".into(), tool.kind)],
        columns: Vec::new(),
        values: Vec::new(),
        param: "t".into(),
        turns: true,
        vars: vec!["t".into()],
        body: CurveBody::Envelope(Generated { flat: Vec::new() }),
        pose_of: Vec::new(),
        home: false,
    });
    Ok(CurveE {
        def: (sk.curve_defs.len() - 1) as u32,
        args: vec![tool],
        unknowns: Vec::new(),
        values: Vec::new(),
        over: crate::model::Running::new(span.running(), crate::units::Dim::ANGLE, from, to),
        home: Home::At(from),
        pose: Vec::new(),
        class: d.class.clone(),
        trim: None,
        extrusion: false,
        length: None,
        turns: None,
        pegs: Vec::new(),
        slides: Vec::new(),
    })
}

/// Waiting profile `l`, generated: its curve, and every trim taken of it meanwhile, written over what
/// its tool and motion are written over.
pub(super) fn late(sk: &mut Sketch, d: &Decl, l: &Late) -> Result<(), String> {
    let made = profile(sk, d, l.tool, l.motion)?;
    let was = sk.curves[l.curve].def;
    for cv in sk.curves.iter_mut().filter(|cv| cv.def == was) {
        cv.def = made.def;
        cv.args.clone_from(&made.args);
        cv.values.clone_from(&made.values);
    }
    Ok(())
}

/// Each planar envelope, built as a curve; returns the statements built, which the spatial
/// pass skips. One whose tool waits for the rows is left to `late`, in `waits_for`.
#[allow(clippy::too_many_arguments)]
pub(super) fn planar_envelopes(sk: &mut Sketch, res: &mut Resolver, map: &mut SourceMap,
    body: &[&Statement], skip: &BTreeSet<StmtId>, diags: &mut Vec<Diag>, waits_for: &mut Vec<Late>)
    -> BTreeSet<StmtId>
{
    let mut made = BTreeSet::new();
    for (at, st) in body.iter().enumerate() {
        let Operation::Decl(d) = &st.kind else { continue };
        if d.kind != EntKind::Envelope || skip.contains(&st.id) {
            continue;
        }
        let operand = |i: usize| -> Option<Result<EntRef, String>> {
            let [Kid::Ref(r)] = d.children.get(i)?.as_slice() else { return None };
            let e = res.lookup(r)?;
            Some(follow_building(sk, res, e, r))
        };
        // an envelope of a spatial operand is the spatial one, built after the solve — and so is
        // a set's, its operand the hidden point the set is applied to (#283)
        let probe = matches!(d.children.first().map(Vec::as_slice),
                             Some([Kid::Ref(r)]) if crate::flatten::is_probe(&r.root.text));
        if probe {
            continue;
        }
        let tool = match operand(0) {
            Some(Ok(e)) if !e.kind.spatial() => e,
            _ => continue,
        };
        made.insert(st.id);
        // the frame it is generated under, seen from the one named — or, `under:` left out,
        // what the tool rides on (#383); the profile rides on its observer
        let under = match d.children.get(1).map(Vec::as_slice) {
            Some([Kid::Ref(r)]) => Some(r),
            _ => None,
        };
        let seen = super::motions::seen(sk, res, d);
        let rides = seen.as_ref().ok().and_then(|s| observer_path(sk, res, *s));
        let under = seen.and_then(|seen| super::motions::reading_of(sk, res, Some(tool), under,
            seen, super::motions::declared_of(d)));
        let built = under.and_then(|motion| {
            let curve = sk.curves.len();
            let cv = if waits(sk, tool) {
                let cv = waiting(sk, d, tool)?;
                waits_for.push(Late { curve, tool, motion, at });
                cv
            } else {
                profile(sk, d, tool, motion)?
            };
            res.profiles.insert(curve, (tool, motion));
            Ok(cv)
        });
        bind(sk, res, map, st, d, built, diags);
        ride_on(sk, res, d, rides);
    }
    made
}

/// The frames a reading's observer rides on and is (#383): where what it generates rides.
pub(super) fn observer_path(sk: &Sketch, res: &Resolver, seen: super::motions::Seen<'_>)
    -> Option<Vec<u32>> {
    let g = seen.by?;
    let e = res.lookup(g).and_then(|e| follow_building(sk, res, e, g).ok())?;
    (e.kind == EntKind::Frame).then(|| {
        let mut path = sk.frames[e.i()].rides.clone();
        path.push(e.i() as u32);
        path
    })
}

/// What a reading made rides on its observer (#383), where it was made and has one.
pub(super) fn ride_on(sk: &mut Sketch, res: &Resolver, d: &Decl, path: Option<Vec<u32>>) {
    if let (Some(path), Some(&e)) = (path, res.of.get(&d.name.key().text)) {
        sk.rides.insert(e, path);
    }
}

/// An envelope built as a curve, bound to its name; or why not, said at its statement.
fn bind(sk: &mut Sketch, res: &mut Resolver, map: &mut SourceMap, st: &Statement, d: &Decl,
        built: Result<CurveE, String>, diags: &mut Vec<Diag>) {
    match built {
        Ok(cv) => {
            let e = EntRef::new(EntKind::Curve, sk.curves.len());
            sk.curves.push(cv);
            res.of.insert(d.name.key().text.clone(), e);
            map.bind(&d.name.key().text, e, d.name.named());
            map.record(st, Made::Ent(e));
        }
        Err(message) => {
            diags.push(Diag::on(Code::E080, st, message));
            res.of.remove(&d.name.key().text);
        }
    }
}

/// Each envelope of a prism's side under a motion keeping the prism's view, built as the curve it
/// stands for (issue #70): `flank := envelope(side, under: m, …)` with `side :=
/// surface(prism, edge: e)` is the surface `e` sweeps extruded square to the view, so it is the
/// planar envelope of `e` (`profile`) marked an extrusion, which a point in space is
/// `coincident` with by its place in the view.  Built with the drawing — before any relation,
/// so a contact may name it — where the surface and the prism are not built yet: the prism is
/// read off its declaration (a face swept by `depth:` or `from:`/`to:`), and the surface checks
/// the edge is a side of it when it is built.  Run once memberships are in, since the view is read off them.  Returns the
/// statements built, which the spatial pass skips.
pub(super) fn extruded_envelopes(sk: &mut Sketch, res: &mut Resolver, map: &mut SourceMap,
    body: &[&Statement], skip: &BTreeSet<StmtId>, diags: &mut Vec<Diag>) -> BTreeSet<StmtId>
{
    let decls: std::collections::BTreeMap<&str, &Decl> = body.iter().filter_map(|st| match &st.kind {
        Operation::Decl(d) => Some((d.name.key().text.as_str(), &**d)),
        _ => None,
    }).collect();
    let decl = |name: &str| decls.get(name).copied();
    let mut made = BTreeSet::new();
    for st in body {
        let Operation::Decl(d) = &st.kind else { continue };
        if d.kind != EntKind::Envelope || skip.contains(&st.id) {
            continue;
        }
        let [Kid::Ref(surface)] = d.children.first().map(Vec::as_slice).unwrap_or_default() else { continue };
        let Some(sd) = decl(&surface.root.text).filter(|sd| sd.kind == EntKind::Surface && surface.path.is_empty()) else {
            continue;
        };
        let (Some([Kid::Ref(solid)]), Some([Kid::Ref(edge)])) =
            (sd.children.first().map(Vec::as_slice), sd.children.get(1).map(Vec::as_slice)) else { continue };
        let prism = decl(&solid.root.text).is_some_and(|x| x.kind == EntKind::Solid && solid.path.is_empty()
            && matches!(x.sweep, Some(crate::syntax::Sweep::Depth { .. } | crate::syntax::Sweep::Prism { .. })));
        if !prism {
            continue;
        }
        let under = match d.children.get(1).map(Vec::as_slice) {
            Some([Kid::Ref(r)]) => Some(r),
            _ => None,
        };
        // the prism the side is of rides as its face's points do (#383)
        let ridden = res.lookup(edge).and_then(|e| follow_building(sk, res, e, edge).ok());
        // one refused is left to the envelope after the solve, which says so
        let Ok(seen) = super::motions::seen(sk, res, d) else { continue };
        let motion = super::motions::reading_of(sk, res, ridden, under, seen,
            super::motions::declared_of(d)).ok()
            .map(|m| EntRef::new(EntKind::Motion, m));
        let Some(motion) = motion else { continue };
        // a turn about a line in space keeps no view: the spatial envelope's, after the solve
        if program(sk, motion.i(), &mut Program::default(), 0).is_err() {
            continue;
        }
        made.insert(st.id);
        let rides = observer_path(sk, res, seen);
        let built = (|| -> Result<CurveE, String> {
            let tool = res.lookup(edge).ok_or_else(|| format!("no such entity: `{}`", edge.root.text))?;
            let tool = follow_building(sk, res, tool, edge)?;
            if !matches!(tool.kind, EntKind::Line | EntKind::Arc) || tool.i() >= sk.count(tool.kind) {
                return Err("a prism's side generates from an edge of its face, a line or an arc".into());
            }
            let mut cv = profile(sk, d, tool, motion.i())?;
            // the view the prism's face is in is the one the motion keeps: every point the curve
            // is written over stands in it, and it stands where it is drawn
            let view = super::planes::plane_of_entity(sk, tool);
            if cv.args.iter().any(|&a| super::planes::plane_of_entity(sk, a) != view) {
                return Err(format!("`{}` generates a surface where its motion keeps the prism's view: the motion's \
                    centres and lines are drawn in that view", d.name.key().text));
            }
            let Some(view) = view else {
                return Err("the prism's face is drawn in no plane: draw it `in` one".into());
            };
            if !sk.plane_fixed(view) {
                return Err("a prism's side generates in a plane that is fixed, not one solved for".into());
            }
            cv.extrusion = true;
            res.profiles.insert(sk.curves.len(), (tool, motion.i()));
            Ok(cv)
        })();
        bind(sk, res, map, st, d, built, diags);
        ride_on(sk, res, d, rides);
    }
    made
}
