//! JSON views of the analysis results.
//!
//! Diagnosis, witness reports, plans and constraint graphs are rich, ragged structures.  Encoding
//! them here — once — is what lets the TypeScript package stay a thin binding: it parses one
//! document instead of reimplementing a dozen accessors, and a second binding would see exactly
//! the same field names.  Hot-path numbers (residuals, Jacobians, drag frames) never go through
//! here.

#[allow(unused_imports)]
use crate::fmath::Det;
use crate::callout::{self, Callout, Seg};
use crate::cgraph::{ConstraintGraph, El, ElKind};
use crate::constraints::{tangency_at, Arg, CKind, Constraint, SpecKind, Touch, ALL_KINDS};
use crate::decompose::{Plan, PlanResult};
use crate::diagnose::{summary as diag_summary, Diagnosis};
use crate::homotopy::Alternative;
use crate::io::describe;
use crate::json::{object, Json};
use crate::kernels::KERNELS;
use crate::model::{EntKind, EntRef, Sketch};
use crate::solve::SolveResult;
use crate::witness::WitnessReport;
use std::collections::BTreeSet;

mod faces;
mod parts;
pub use faces::{face_text, given_faces, given_faces_json, FaceRead};
pub use parts::{given_parts, given_parts_json, part_text, PartRead};

fn ids(v: &[u32]) -> Json {
    Json::Arr(v.iter().map(|&x| Json::Int(x as i64)).collect())
}

fn idx(v: &[usize]) -> Json {
    Json::Arr(v.iter().map(|&x| Json::Int(x as i64)).collect())
}

fn floats(v: &[f64]) -> Json {
    Json::Arr(v.iter().map(|&x| Json::Num(x)).collect())
}

pub fn ent_json(e: EntRef) -> Json {
    Json::Arr(vec![Json::Str(e.kind.as_str().to_string()), Json::Int(e.idx as i64)])
}

pub fn el_json(e: El) -> Json {
    let k = match e.kind {
        ElKind::P => "P",
        ElKind::L => "L",
        ElKind::V => "V",
    };
    Json::Arr(vec![Json::Str(k.to_string()), Json::Int(e.idx as i64)])
}

pub fn el_from_json(v: &Json) -> Option<El> {
    let a = v.arr();
    if a.len() != 2 {
        return None;
    }
    let kind = match a[0].as_str() {
        "P" => ElKind::P,
        "L" => ElKind::L,
        "V" => ElKind::V,
        _ => return None,
    };
    Some(El::new(kind, a[1].as_i64() as i32))
}

pub fn solve_result_json(r: &SolveResult) -> Json {
    object([
        ("success", r.success.into()),
        ("settled", r.settled().into()),
        ("outcome", r.outcome().into()),
        ("status", (r.status as i64).into()),
        ("message", r.message.clone().into()),
        ("residualNorm", r.residual_norm.into()),
        ("maxResidual", r.max_residual.into()),
        ("nfev", (r.nfev as i64).into()),
        ("njev", (r.njev as i64).into()),
        ("timeS", r.time_s.into()),
        ("method", r.method.clone().into()),
        ("iterations", (r.iterations as i64).into()),
        ("rank", r.rank.map(|v| v as i64).into()),
    ])
}

pub fn plan_result_json(r: &PlanResult) -> Json {
    object([
        ("success", r.success.into()),
        ("maxResidual", r.max_residual.into()),
        ("fellBack", r.fell_back.into()),
        ("nSteps", (r.n_steps as i64).into()),
        ("numeric", r.numeric.as_ref().map(solve_result_json).unwrap_or(Json::Null)),
    ])
}

pub fn witness_json(sk: &Sketch, w: &WitnessReport) -> Json {
    let deps: Vec<Json> = w
        .dependencies
        .iter()
        .map(|d| {
            object([
                ("constraint", (d.constraint as i64).into()),
                ("impliedBy", ids(&d.implied_by)),
                ("theorem", d.theorem.into()),
                (
                    "describe",
                    sk.constraint(d.constraint).map(describe).unwrap_or_default().into(),
                ),
            ])
        })
        .collect();
    let motions: Vec<Json> = w
        .motions
        .iter()
        .map(|m| {
            object([
                ("velocity", floats(&m.velocity)),
                ("rigid", m.rigid.into()),
                ("movingParams", ids(&w.moving_params(m, 1e-3))),
            ])
        })
        .collect();
    object([
        ("xWitness", floats(&w.x_witness)),
        ("usedCurrent", w.used_current.into()),
        ("numericRank", (w.numeric_rank as i64).into()),
        ("blocked", (w.blocked as i64).into()),
        ("dependencies", Json::Arr(deps)),
        ("motions", Json::Arr(motions)),
        ("movable", idx(&w.movable)),
        ("warnings", Json::Arr(w.warnings.iter().map(|s| Json::Str(s.clone())).collect())),
        ("nDof", (w.n_dof() as i64).into()),
        ("nInternalDof", (w.n_internal_dof() as i64).into()),
        ("summary", w.summary().into()),
    ])
}

pub fn diagnosis_json(sk: &Sketch, d: &Diagnosis) -> Json {
    let components: Vec<Json> = d
        .components
        .iter()
        .map(|c| {
            object([
                ("params", ids(&c.params)),
                ("constraints", ids(&c.constraints)),
                ("structuralRank", (c.structural_rank as i64).into()),
                ("dof", c.dof.into()),
            ])
        })
        .collect();
    let entity_state: Vec<Json> = d
        .entity_state
        .iter()
        .map(|(&e, &s)| {
            Json::Arr(vec![
                Json::Str(e.kind.as_str().to_string()),
                Json::Int(e.idx as i64),
                Json::Str(s.as_str().to_string()),
            ])
        })
        .collect();
    let mut o = object([
        ("nParams", (d.n_params as i64).into()),
        ("nEquations", (d.n_equations as i64).into()),
        ("structuralRank", (d.structural_rank as i64).into()),
        ("numericRank", d.numeric_rank.map(|v| v as i64).into()),
        // a conflict search called for and left to another
        ("searching", d.searching.into()),
        ("numericSkipped", d.numeric_skipped.into()),
        ("byParts", d.by_parts.into()),
        ("geometricDependency", (d.geometric_dependency as i64).into()),
        ("shaky", (d.shaky as i64).into()),
        ("over", ids(&d.over)),
        ("moving", ids(&d.moving)),
        ("implied", ids(&d.implied)),
        // a row said twice across statements none of which can go whole (#850)
        ("saidTwice", ids(&d.said_twice)),
        ("expected", ids(&d.expected)),
        ("claimsTheorem", ids(&d.claims_theorem)),
        // the theorems whose margin is proved, `[id, margin]`: empty where none was asked for
        (
            "claimsCertified",
            Json::Arr(
                d.claims_certified
                    .iter()
                    .map(|&(id, m)| Json::Arr(vec![Json::Int(id as i64), m.into()]))
                    .collect(),
            ),
        ),
        ("claimsViolated", ids(&d.claims_violated)),
        ("claimsConsuming", ids(&d.claims_consuming)),
        // each claim of a curve's points (#1669): `holds` null where it is not told, with why, and
        // the place it comes nearest to breaking, or to holding, or is not told at
        ("claimsAlong", Json::Arr(d.claims_along.iter().map(claim_along_json).collect())),
        ("claimsOver", Json::Arr(d.claims_over.iter().map(|l| limit_json(sk, l)).collect())),
        ("boundsViolated", ids(&d.bounds_violated)),
        ("boundsActive", ids(&d.bounds_active)),
        // the limits along a parameter (#74): each place one has least room at
        ("limits", Json::Arr(d.limits.iter().map(|l| limit_json(sk, l)).collect())),
        // each bound read along a curve (#74): what it measures where it is nearest to breaking,
        // where that is, and how many places of the curve were read
        (
            "boundsAlong",
            Json::Arr(sk.constraints.iter().filter(|c| c.ranged.is_some() && !c.claim).map(|c| {
                let p = crate::solve::ranged::nearest(sk, c).filter(|p| p.reading.is_finite());
                object([
                    ("constraint", (c.id as i64).into()),
                    ("holds", (!d.bounds_violated.contains(&c.id)).into()),
                    ("reading", p.map_or(Json::Null, |p| Json::Num(p.reading))),
                    ("at", p.map_or(Json::Null, |p| Json::Num(p.at))),
                    ("point", p.map_or(Json::Null, |p| floats(&p.point))),
                    ("samples", (crate::solve::ranged::SAMPLES as i64).into()),
                ])
            }).collect()),
        ),
        // the orientations the document states that the solution breaks, by record key (#157)
        (
            "orientationsViolated",
            Json::Arr(d.orientations_violated.iter().map(|k| Json::Str(k.clone())).collect()),
        ),
        ("collapsed", ids(&d.collapsed)),
        // each energy's verdict, by its terms' constraints (#121): `[id, "minimum", asked]`, the
        // last whether it is what the statement asked for — a minimum of a `minimizes`
        (
            "extrema",
            Json::Arr(
                d.extrema
                    .iter()
                    .map(|&(id, v)| {
                        let asked = crate::variational::asked(sk, id) == v;
                        Json::Arr(vec![Json::Int(id as i64), Json::Str(v.name().into()), asked.into()])
                    })
                    .collect(),
            ),
        ),
        // each `least`'s verdict (§9.13, #74): its constraint, whether it is met, whether it is told to
        // be the least, and what is said
        (
            "leasts",
            Json::Arr(d.leasts.iter().map(|s| {
                let said = least_text(sk, s, &|r| Some(crate::model::entity_name(r)));
                Json::Arr(vec![
                    Json::Int(s.cid as i64), s.verdict.met().into(), s.verdict.told().into(), Json::Str(said),
                ])
            }).collect()),
        ),
        // the claims about solids, each with what was measured and how far the faceting could be
        // wrong — there is no `consuming` here, since a solid claim compiles no row to consume
        // rank with (§9.8)
        (
            "solidClaims",
            Json::Arr(
                d.solid_claims
                    .iter()
                    .map(|v| as_drawn_json(sk, solid_claim_json(v)))
                    .chain(d.clear_among.iter().map(|v| clear_among_json(sk, v)))
                    .collect(),
            ),
        ),
        // what the ones certified rest on, where one is
        ("solidClaimsRest", certified_solids_text(&d.solid_claims).map_or(Json::Null, Json::from)),
        // each curve said to lie on a face, stated and claimed, read off the exact face (#1394)
        ("onFaces", Json::Arr(d.on_faces.iter().map(|v| {
            let o = on_face_json(sk.units, v);
            if v.on.claim { as_drawn_json(sk, o) } else { o }
        }).collect())),
        // each two faces claimed to touch (#1895)
        ("faceTouches", Json::Arr(
            d.face_touches.iter().map(|v| as_drawn_json(sk, touch_json(sk.units, v))).collect())),
        ("underParams", ids(&d.under_params)),
        ("structuralUnderParams", ids(&d.structural_under_params)),
        ("components", Json::Arr(components)),
        ("entityState", Json::Arr(entity_state)),
        (
            "rigidClusters",
            Json::Arr(d.rigid_clusters.iter().map(|c| idx(c)).collect()),
        ),
        ("redundantDistances", ids(&d.redundant_distances)),
        ("violated", ids(&d.violated)),
        ("conflicts", d.conflicts.as_ref().map(|c| ids(c)).unwrap_or(Json::Null)),
        // each stated turn of the conflict (#1763), by its three points in the order it states them
        ("conflictTurns", Json::Arr(d.conflict_turns.iter().filter_map(|k| {
            Some(Json::Arr(turn_points(sk, k)?.map(|p| Json::from(p as i64)).to_vec()))
        }).collect())),
        // each figure held where it cannot be drawn, and why (#1723): `[kind, index, words]`
        ("undrawable", Json::Arr(d.undrawable.iter().map(|&e| {
            Json::Arr(vec![e.kind.as_str().into(), Json::Int(e.idx as i64),
                           crate::diagnose::undrawable_text(sk, e).into()])
        }).collect())),
        // each requirement out of reach of what drives it, and why (#510 P7): `[id, words]`
        (
            "outOfReach",
            Json::Arr(d.out_of_reach.iter().map(|(id, text)| {
                Json::Arr(vec![Json::Int(*id as i64), Json::Str(text.clone())])
            }).collect()),
        ),
        // those of them met only by a length below nothing
        ("negative", ids(&d.negative)),
        ("warnings", Json::Arr(d.warnings.iter().map(|s| Json::Str(s.clone())).collect())),
        ("witness", d.witness.as_ref().map(|w| witness_json(sk, w)).unwrap_or(Json::Null)),
        ("dof", d.dof.into()),
        ("structuralDof", d.structural_dof.into()),
        ("nRedundant", d.n_redundant.into()),
        ("structuralNRedundant", d.structural_n_redundant.into()),
        ("status", d.status.as_str().into()),
        ("summary", diag_summary(d).into()),
        // what each declared parameter drives (#391 S4); how far the drawing is followed along
        // it is a march, asked of `parameter_text` and not of every diagnosis
        ("parameters", Json::Arr(d.parameters.iter().map(|p| {
            let mut o = object([
                ("name", p.name.as_str().into()),
                ("readers", ids(&p.readers)),
                ("dof", p.dof.map(|n| n as i64).into()),
            ]);
            // both read with every other parameter where it is held as this one runs (#1548)
            if !p.readers.is_empty() {
                set_held(&mut o, &crate::follow::held_beside(sk, &p.name));
            }
            o
        }).collect())),
    ]);
    // each of these claims judged at the drawing alone, which has numbers with limits (#1898)
    if toleranced(sk) { o.set("claimsAsDrawnOnly", true.into()); }
    o
}

/// **What an energy came to** (§9.10, #121), of its statement as `said`: its verdict, and why, where it
/// is proven to have no least (`variational::without_least`).
pub fn energy_text(verdict: crate::variational::Extremum, said: &str) -> String {
    use crate::variational::Extremum;
    let why = match verdict {
        Extremum::NoLeast | Extremum::NoGreatest => "; it only rises with the curvature, or only \
            falls, so an end free to turn bends ever farther: say which way the curve leaves that end, \
            or state another energy",
        _ => "",
    };
    format!("{}: {said}{why}", verdict.name())
}

/// **What a `least` came to** (§9.13, #74), in a reader's words: the number and where it is, what
/// it stands on, or why there is none.
pub fn least_text(
    sk: &Sketch,
    s: &crate::least::Settled,
    name: &dyn Fn(EntRef) -> Option<String>,
) -> String {
    use crate::least::Verdict;
    let of = crate::least::name_of(sk, s.cid);
    let said = |id: u32| {
        sk.constraint(id).map_or(String::new(), |c| crate::io::describe_with(c, None, name))
    };
    let at = crate::least::value(sk, s.cid)
        .map_or(String::new(), |(v, d)| {
            let v = crate::expr::reading(crate::constraints::SpecKind::Scalar, v);
            d.number_text(v.parse().unwrap_or(0.0), sk.units)
        });
    let on = match s.held_by.iter().map(|&b| format!("`{}`", said(b))).collect::<Vec<_>>() {
        v if v.is_empty() => String::new(),
        v => format!(", held at {}", v.join(" and ")),
    };
    match &s.verdict {
        Verdict::Least => format!("least {of}: {at}, least near where it is drawn{on}"),
        Verdict::Degenerate => format!(
            "least {of}: {at}{on}, but a freedom moves it by less than can be told: it may not be \
             the least near where it is drawn"),
        Verdict::Slow => format!(
            "least {of}: {at}{on}, as low as is told: it still falls, by less in ten steps than a \
             bound is held to, and the drawing keeps the freedom it falls by"),
        Verdict::Unmoved => format!("least {of}: {at}, which nothing moves"),
        Verdict::Falls(who) => {
            let who = who.map(|p| EntRef::point(p as usize))
                .map(|p| name(p).unwrap_or_else(|| crate::model::entity_name(p)))
                .map_or(String::new(), |p| format!(" as {p} runs off"));
            format!("no least {of}: it falls without end{who}")
        }
        Verdict::Vanishes => format!("no least {of}: nothing holds {of} up, it shrinks to nothing"),
        Verdict::Nothing => format!("the least {of} is exactly nothing: state it 0"),
        Verdict::Spent(c) => format!(
            "no least {of}: nothing holds {of} up, it falls until `{}` comes to nothing", said(*c)),
        Verdict::Shrinks(k) => {
            let k = EntRef::new(crate::model::EntKind::Circle, *k as usize);
            let k = name(k).unwrap_or_else(|| crate::model::entity_name(k));
            format!("no least {of}: it falls until {k} has shrunk to nothing")
        }
        Verdict::Turns => format!("no least {of}: it falls until a stated orientation turns over"),
        Verdict::Halts { on, at, bars } => {
            let said = |k, i: u32| {
                let e = EntRef::new(k, i as usize);
                name(e).unwrap_or_else(|| crate::model::entity_name(e))
            };
            let line = |i| said(crate::model::EntKind::Line, i);
            let why = bars.map_or(String::new(), |[a, b]| {
                format!(", {} and {} in one line there", line(a), line(b))
            });
            format!("no least {of}: it falls until `{}` can no longer be drawn whole: its motion \
                     comes to a limit at {}{why}, and past that it stops short",
                    said(crate::model::EntKind::Curve, *on),
                    crate::follow::at_text(&sk.curve_over(*on as usize), at.at, sk.units))
        }
        Verdict::Shared(other) => format!(
            "no least {of}: `{}` moves by a freedom it takes, and two leasts must share none",
            said(*other)),
        Verdict::Unread(c) => format!(
            "no least {of}: how `{}` curves is not surely known, so whether {of} is least is not \
             told", said(*c)),
        Verdict::Lost => format!("no least {of} is found from where it is drawn"),
    }
}

/// **An orientation the document states, as a statement** (§9.6, #157): the record `key` of
/// `Sketch::orientations` written back as the call it is, `ccw(a, b, c)`, its points in the
/// record's order, the first two swapped where it turns clockwise, and named by `name` where it
/// names them.  `None` for a key that is no stated orientation of three points.
pub fn orientation_text(
    sk: &Sketch,
    key: &str,
    name: &dyn Fn(EntRef) -> Option<String>,
) -> Option<String> {
    let names: Vec<String> = turn_points(sk, key)?.iter()
        .map(|&p| name(EntRef::point(p)).unwrap_or_else(|| crate::model::entity_name(EntRef::point(p))))
        .collect();
    Some(format!("ccw({})", names.join(", ")))
}

/// The three points of the stated orientation `key`, counter-clockwise as it states them.
pub fn turn_points(sk: &Sketch, key: &str) -> Option<[usize; 3]> {
    let [a, b, c] = crate::solve::orientation_triangle(sk, key)?;
    Some(if *sk.orientations.get(key)? >= 0 { [a, b, c] } else { [b, a, c] })
}

/// **How a drawing runs over its declared parameter `name`** (#391 S4), in a reader's words: how
/// far it is followed (`follow::followed`), what each other parameter the drawing reads was held at
/// (`follow::held_beside`, #1548) and, where the march stopped short, the singular instant it
/// stopped at — or why it is not followed at all.
pub fn parameter_text(sk: &Sketch, name: &str) -> String {
    let followed = crate::follow::followed(sk, name);
    match followed.as_ref() {
        Err(why) => format!("{name}: not followed — {why}"),
        Ok(f) => {
            let at = |v: f64| crate::follow::reading(&f.over, v, sk.units);
            let held = crate::follow::held_text(&crate::follow::held_beside(sk, name));
            let reach = format!("{name}: followed from {} to {}{held}", at(f.over.from),
                                at(f.reached()));
            match &f.singular {
                Some(s) => format!("{reach}, {}", s.text(&f.over, sk.units)),
                None => reach,
            }
        }
    }
}

/// **The bounds read along curves** (§9.6, #74), a line each: the statement, whether it holds, what
/// it measures where it comes nearest to breaking — or, of some point, to holding — and that between
/// the places read it is judged by sampling.
pub fn ranged_texts(sk: &Sketch, map: &crate::program::SourceMap) -> Vec<String> {
    let tol = crate::solve::bound_tol(sk);
    sk.constraints.iter().filter(|c| !c.claim).filter_map(|c| {
        let r = c.ranged?;
        let name = |e| map.said(e);
        let text = crate::io::describe_with(c, map.word_of(c.id), &name);
        let curve = name(r.on).unwrap_or_else(|| "the curve".into());
        let holds = crate::solve::bound_reading(sk, c, tol).is_some_and(|b| b.holds);
        let verdict = if holds { "holds" } else { "is broken" };
        let near = crate::solve::ranged::nearest(sk, c);
        let at = match near.filter(|p| p.reading.is_finite()) {
            None => format!("`{curve}` has no point somewhere along it"),
            Some(p) => {
                let (m, at) = place_text(sk, c, &p);
                format!("{} {m} at {at}", if r.every { "at its nearest to breaking" }
                        else { "nearest it" })
            }
        };
        Some(format!("{text} {verdict}: {at}; read at {} places along `{curve}` and closed on \
                      between them, so sampled and not proved", crate::solve::ranged::SAMPLES))
    }).collect()
}

/// What bound `c` measures at a place of its curve, and the place, as a report says them.
fn place_text(sk: &Sketch, c: &Constraint, p: &crate::solve::ranged::Place) -> (String, String) {
    let grain = 1e-7 * sk.extent();
    let long = |v: f64| {
        let v = if v.abs() < grain { 0.0 } else { v };
        let v = crate::expr::reading(SpecKind::Length, v).parse().unwrap_or(v);
        crate::units::Dim::LENGTH.number_text(v, sk.units)
    };
    let m = match c.kind.dimension_kind() {
        SpecKind::Length => long(p.reading),
        kind => crate::expr::reading(kind, p.reading),
    };
    (m, format!("({})", p.point.map(long).join(", ")))
}

/// **The claims of a curve's points, judged** (§9.7, #1669), a line each: `claim every q in path: q
/// distance(<= 2mm) l — holds, proved all along `path`: at its nearest to breaking 1.93mm at (…)`;
/// refuted, the place that breaks it and by how much; not told, where and why.
pub fn claims_along_texts(sk: &Sketch, d: &Diagnosis, map: &crate::program::SourceMap)
    -> Vec<String> {
    use crate::solve::ranged::proved::Outcome;
    d.claims_along.iter().filter_map(|j| {
        let c = sk.constraint(j.id)?;
        let r = c.ranged?;
        let name = |e| map.said(e);
        let text = crate::io::describe_with(c, map.word_of(c.id), &name);
        let curve = name(r.on).unwrap_or_else(|| "the curve".into());
        let place = j.place.filter(|p| p.reading.is_finite()).map(|p| (place_text(sk, c, &p), p));
        let nowhere = format!("`{curve}` has no point somewhere along it");
        let past = |p: &crate::solve::ranged::Place| match c.kind.dimension_kind() {
            SpecKind::Length => {
                let v = crate::expr::reading(SpecKind::Length, p.over).parse().unwrap_or(p.over);
                crate::units::Dim::LENGTH.number_text(v, sk.units)
            }
            kind => crate::expr::reading(kind, p.over),
        };
        let said = match (&j.outcome, place) {
            (Outcome::Holds, Some(((m, at), _))) if r.every => format!(
                "holds, proved all along `{curve}`: at its nearest to breaking {m} at {at}"),
            (Outcome::Holds, Some(((m, at), _))) => format!("holds, proved: {m} at {at}"),
            (Outcome::Holds, None) => "holds, proved".into(),
            (Outcome::Broken, Some(((m, at), p))) if r.every => format!(
                "refuted: {m} at {at}, {} past its edge", past(&p)),
            (Outcome::Broken, Some(((m, at), p))) => format!(
                "refuted, proved all along `{curve}`: nearest it {m} at {at}, {} past its edge",
                past(&p)),
            (Outcome::Broken, None) => format!("refuted: {nowhere}"),
            (Outcome::Open(why), Some(((m, at), _))) => {
                format!("not proved: {why}; read there, {m} at {at}")
            }
            (Outcome::Open(why), None) => format!("not proved: {why}"),
        };
        Some(as_drawn(sk, &format!("{text} — {said}")))
    }).collect()
}

/// `claims_along_texts`'s as the JSON report carries each.
fn claim_along_json(j: &crate::solve::ranged::proved::Judged) -> Json {
    use crate::solve::ranged::proved::Outcome;
    let p = j.place.filter(|p| p.reading.is_finite());
    object([
        ("constraint", (j.id as i64).into()),
        ("holds", match j.outcome {
            Outcome::Holds => true.into(),
            Outcome::Broken => false.into(),
            Outcome::Open(_) => Json::Null,
        }),
        ("why", match &j.outcome {
            Outcome::Open(why) => why.as_str().into(),
            _ => Json::Null,
        }),
        ("reading", p.map_or(Json::Null, |p| Json::Num(p.reading))),
        ("past", p.map_or(Json::Null, |p| Json::Num(p.over))),
        ("at", p.map_or(Json::Null, |p| Json::Num(p.at))),
        ("point", p.map_or(Json::Null, |p| floats(&p.point))),
    ])
}

/// **A spline through corners that runs against the line its end is held along** (§6.1 [0.111]), a
/// line each end: `cable: arrives at p3 against socket (p3 to q3): …`.  Its end lies along the line,
/// and the least bending says which way it runs there, whichever way the line was drawn; so this
/// is a note of a drawing that is solved, and no fault of it.
///
/// Each such end is read off what the spline was made of (`flatten::through`): the line `#srun` or
/// `#erun` from its corner, stated parallel to the one written.
pub fn against_texts(sk: &Sketch, map: &crate::program::SourceMap) -> Vec<String> {
    use crate::constraints::CKind;
    let point = |p: usize| map.said(EntRef::point(p)).filter(|n| !n.contains('#'));
    let mut out = Vec::new();
    for i in 0..sk.splines.len() {
        let spline = EntRef::new(EntKind::Spline, i);
        let (Some(key), Some(said)) = (map.name_of(spline), map.said(spline)) else { continue };
        let ctrl = &sk.splines[i].ctrl;
        for (tag, first, last) in [("s", 0, 1), ("e", ctrl.len() - 2, ctrl.len() - 1)] {
            let Some(run) = map.ent_named(&format!("{key}.#{tag}run")) else { continue };
            let along = sk.constraints.iter()
                .filter(|c| matches!(c.kind, CKind::Parallel | CKind::Parallel3))
                .find_map(|c| match c.entities()[..] {
                    [a, b, ..] if a == run => Some(b),
                    _ => None,
                });
            let Some(along) = along else { continue };
            let Ok(way) = crate::diagnose::analysis::direction(sk, along) else { continue };
            let at = |k: usize| sk.world_point(ctrl[k] as usize);
            let runs = crate::space::dot(crate::space::sub(at(last), at(first)), way);
            if runs >= -1e-9 * sk.extent() {
                continue;
            }
            let (does, corner) = match tag {
                "s" => ("leaves", ctrl[first]),
                _ => ("arrives at", ctrl[last]),
            };
            let corner = point(corner as usize)
                .unwrap_or_else(|| if tag == "s" { "its start" } else { "its end" }.into());
            let mut line = map.said(along).unwrap_or_else(|| "the line it is given".into());
            if along.kind == EntKind::Line {
                let l = &sk.lines[along.i()];
                if let (Some(a), Some(b)) = (point(l.p1 as usize), point(l.p2 as usize)) {
                    line += &format!(" ({a} to {b})");
                }
            }
            out.push(format!("{said}: {does} {corner} against {line}: the least bending through \
                              these corners runs the other way there"));
        }
    }
    out
}

/// **The sets a drawing puts points on** (§6.21, #106), a line each: the curve traced from the
/// point `name` calls it, how long and how it ends, or the surface and whether it closes, and where another piece of it is, if one is
/// found — or why it is not drawn.
pub fn set_texts(sk: &Sketch, name: &dyn Fn(EntRef) -> Option<String>) -> Vec<String> {
    use crate::set_trace::{beyond, elsewhere, pieces, sheets, Ends, Stop, Why};
    let mut out: Vec<String> = Vec::new();
    let surfaces = sheets(sk);
    for (i, piece) in pieces(sk) {
        let u = &sk.set_uses[i];
        let point = EntRef::point(u.point as usize);
        // a tangency's contact is the use's own, and called nothing a reader wrote
        let from = match name(point).filter(|n| !n.contains('#')) {
            Some(n) => format!("`{n}`"),
            None => "where it is touched".to_string(),
        };
        let long = |v: f64| {
            let v = crate::expr::reading(SpecKind::Length, v).parse().unwrap_or(v);
            crate::units::Dim::LENGTH.number_text(v, sk.units)
        };
        // a place as the point's own drawing has it: two numbers in a plane, three in space
        let place = |w: [f64; 3]| {
            let at = match (sk.points[u.point as usize].z, sk.plane_of(u.point as usize)) {
                (Some(_), _) => w.to_vec(),
                (None, f) => {
                    let b = f.map_or_else(crate::plane::Basis::page, |f| sk.basis(f));
                    let (x, y) = b.view_coords(w);
                    vec![x, y]
                }
            };
            // to what a place found is good for: a zero reads as one
            let grain = 1e-7 * sk.extent();
            let at = at.into_iter().map(|v| if v.abs() < grain { 0.0 } else { v });
            format!("({})", at.map(long).collect::<Vec<_>>().join(", "))
        };
        let said = match piece.as_ref() {
            Ok(p) => {
                let l = long(p.length());
                let (first, last) = (p.pts[0], p.pts[p.pts.len() - 1]);
                let mut s = match p.ends {
                    Ends::Closed => format!("a closed curve {l} long, drawn from {from}"),
                    Ends::Open { back: Stop::Bound, on: Stop::Bound } => format!(
                        "a curve {l} long from {} to {}, drawn from {from}", place(first), place(last)),
                    Ends::Open { back: Stop::Past, on: Stop::Past } =>
                        format!("a curve that runs on both ways, drawn from {from}"),
                    Ends::Open { back, .. } => format!(
                        "a curve from {} that runs on, drawn from {from}",
                        place(if back == Stop::Bound { first } else { last })),
                };
                if let Some(w) = elsewhere(sk, i, p) {
                    s.push_str(&format!("; it is also at {}, which this piece does not reach: a \
                                         point put on it there draws that piece", place(w)));
                }
                s
            }
            Err(Why::Surface) if sk.points[u.point as usize].z.is_none() =>
                "not drawn: it is an area".into(),
            Err(Why::Surface) => match surfaces.iter().find(|s| s.0 == i).map(|s| s.1.as_ref()) {
                // another point's, said there
                None => continue,
                Some(Ok(s)) => {
                    let mut said = match (s.closed(), s.past) {
                        (true, _) => format!("a closed surface, drawn from {from}"),
                        (_, true) => format!("a surface that runs on, drawn from {from}"),
                        _ => format!("a surface with an edge, drawn from {from}"),
                    };
                    if let Some(&w) = s.lost.first() {
                        said.push_str(&format!("; left open near {}, where it comes to a point, \
                            crosses itself or turns too sharply to follow", place(w)));
                    }
                    if let Some(w) = beyond(sk, i, s) {
                        said.push_str(&format!("; it is also at {}, which this piece does not \
                            reach: a point put on it there draws that piece", place(w)));
                    }
                    said
                }
                Some(Err(Why::Crossing(w))) => format!("not drawn from {from}: at {} it comes to a \
                    point, crosses itself or turns too sharply to follow", place(*w)),
                Some(Err(_)) => format!("not drawn: {from} is not on it"),
            },
            Err(Why::Alone) => format!("not drawn: it is {from} alone, and nowhere beside it"),
            Err(Why::Crossing(w)) => format!("not drawn from {from}: at {} nothing says which way it \
                goes on — branches cross there, it comes to a point, or it only touches the view", place(*w)),
            Err(Why::Unread(m)) => format!("not drawn from {from}: {m}"),
            Err(Why::Broken) => format!("not drawn: {from} is not on it"),
        };
        let line = format!("set {}: {said}", u.set.replace('#', "."));
        if !out.contains(&line) {
            out.push(line);
        }
    }
    out
}

/// **The materials a drawing states** (#510 P3): each as the document JSON holds it
/// (`io::material_json`, its properties in SI), its `text` in the core's words, and `solids`, the
/// indices of the solids made of it.
pub fn materials_json(sk: &Sketch) -> Json {
    Json::Arr(sk.materials.values().map(|m| {
        let mut o = crate::io::material_json(m);
        o.set("text", Json::Str(material_text(sk, &m.name)));
        let of = made_of(sk, &m.name).map(|i| Json::Int(i as i64));
        o.set("solids", Json::Arr(of.collect()));
        o
    }).collect())
}

/// The solids made of material `name`, by index.
fn made_of<'a>(sk: &'a Sketch, name: &'a str) -> impl Iterator<Item = usize> + 'a {
    (0..sk.solids.len()).filter(move |&i| sk.solids[i].material.as_deref() == Some(name))
}

/// A material as a reader reads it, and what is made of it — its solids, then its beams (#510
/// S0): `steel: E 200GPa, nu 0.3, of arm`.
pub fn material_text(sk: &Sketch, name: &str) -> String {
    let Some(m) = sk.materials.get(name) else { return format!("{name}: no material") };
    let beams = sk.beams.iter().filter(|b| b.material.as_deref() == Some(name));
    let of: Vec<String> = made_of(sk, name).map(|i| sk.solid_name(i))
        .chain(beams.map(|b| b.name.clone())).collect();
    if of.is_empty() {
        format!("{}, of no solid", m.text())
    } else {
        format!("{}, of {}", m.text(), of.join(", "))
    }
}

/// **What each load scenario says** (#510 P7, S0) at the solved drawing `sk`: per scenario, its
/// name, its words (`diagnose::analysis::scenario_read`) — the motions its supports leave free,
/// each re-entrant edge where a `safety` it states is unbounded, what its frames cannot be read
/// under — and each requirement a frame answers (`scenario_answers`); none where all is well.
pub fn scenarios_json(sk: &Sketch, scenarios: &[crate::program::Stated]) -> Json {
    Json::Arr(scenarios.iter().map(|s| {
        let (words, read) = crate::diagnose::analysis::scenario_read(sk, &s.scenario);
        scenario_json(sk, s, words, &read)
    }).collect())
}

/// One scenario's record in `scenarios_json`: its name, its words and its answers, each with
/// `index`, the requirement's place among the scenario's.
fn scenario_json(sk: &Sketch, s: &crate::program::Stated, words: Vec<String>,
                 read: &crate::beams::Read) -> Json {
    let answers = scenario_answers(sk, s, read).into_iter().map(|a| object([
        ("index", Json::Int(a.index as i64)),
        ("requirement", a.head.as_str().into()),
        ("grade", a.grade.into()),
        ("value", a.value.map_or(Json::Null, Json::from)),
        ("error", a.error.map_or(Json::Null, Json::from)),
        ("holds", a.holds.map_or(Json::Null, Json::from)),
        ("text", a.text.as_str().into()),
    ]));
    object([
        ("name", s.scenario.name.as_str().into()),
        ("words", Json::Arr(words.into_iter().map(Json::Str).collect())),
        ("answers", Json::Arr(answers.collect())),
    ])
}

/// **What every load scenario says, and scenario `drawn`'s picture** (#510): `scenarios_json`,
/// and beside it the picture of the one asked to be drawn (`deformed::Picture`, `picture_json`)
/// — its answers and its picture one reading, each body analysed once for both — or `null`
/// where `drawn` is none of them; and what the drawing's masses and volumes come to
/// (`measures_json`), read with them since a solid's may be meshed for seconds too.
pub fn scenarios_pictured_json(sk: &Sketch, scenarios: &[crate::program::Stated],
                               measures: &[crate::program::MeasureStated], drawn: Option<usize>)
    -> Json
{
    let mut picture = Json::Null;
    let all = scenarios.iter().enumerate().map(|(k, s)| {
        let (words, read) = if Some(k) == drawn {
            let (words, read, p) = crate::diagnose::analysis::scenario_pictured(sk, &s.scenario);
            picture = picture_json(sk, &p);
            (words, read)
        } else {
            crate::diagnose::analysis::scenario_read(sk, &s.scenario)
        };
        scenario_json(sk, s, words, &read)
    }).collect();
    object([("scenarios", Json::Arr(all)), ("picture", picture),
            ("measures", measures_json(sk, measures))])
}

/// **The sizes a page reads its scenarios at, coarsest first** (#510): each element four times
/// the readers' own size, then twice, then their own.  Each level's error is estimated against
/// the level before it, so the last is `scenarios_pictured_json`'s reading — its own size against
/// twice as coarse — and the first, a fraction of the cost, comes in seconds.
pub const LEVELS: [f64; 3] = [4.0, 2.0, 1.0];

/// **Every scenario read progressively** (#510, `LEVELS`): a level a `next`, coarsest first,
/// each holding what it read for the next to estimate its error against.  What a page's worker
/// steps, posting each level as it comes and stopping when the drawing changes.  The drawing's
/// masses and volumes answer no level (`measures_json`): read with the first, they stand beside
/// every one; and a drawing with no scenario is read once, its last.
#[derive(Clone, Debug, Default)]
pub struct Levels {
    at: usize,
    last: Vec<Option<crate::beams::Read>>,
    measures: Option<Json>,
}

impl Levels {
    pub fn new() -> Levels {
        Levels::default()
    }

    /// Whether every level has been read.
    pub fn done(&self) -> bool {
        self.at >= LEVELS.len()
    }

    /// **The next level**: `scenarios_pictured_json`'s `{ "scenarios", "picture", "measures" }`
    /// read at it — its answers' errors against the level before, none at the first — with
    /// `"level"`, how many times the readers' size its elements are, `"final"`, whether it is the
    /// last, and `"levelText"`, what it is in the core's words (empty at the last).  `None` once
    /// done.
    pub fn next(&mut self, sk: &Sketch, scenarios: &[crate::program::Stated],
                measures: &[crate::program::MeasureStated], drawn: Option<usize>)
        -> Option<Json>
    {
        if scenarios.is_empty() {
            self.at = self.at.max(LEVELS.len() - 1);
        }
        let coarser = *LEVELS.get(self.at)?;
        let measures = self.measures.get_or_insert_with(|| measures_json(sk, measures)).clone();
        self.last.resize(scenarios.len(), None);
        let mut picture = Json::Null;
        let all = scenarios.iter().enumerate().map(|(k, s)| {
            let (words, read, p) = crate::diagnose::analysis::scenario_read_at(
                sk, &s.scenario, coarser, self.last[k].as_ref(), Some(k) == drawn);
            if Some(k) == drawn {
                picture = picture_json(sk, &p);
            }
            let out = scenario_json(sk, s, words, &read);
            self.last[k] = Some(read);
            out
        }).collect();
        self.at += 1;
        let last = self.done();
        Some(object([
            ("scenarios", Json::Arr(all)),
            ("picture", picture),
            ("measures", measures),
            ("level", coarser.into()),
            ("final", last.into()),
            ("levelText", level_text(self.at - 1).into()),
        ]))
    }
}

/// What reading `LEVELS[k]` is, as a page says it while the next is read.
fn level_text(k: usize) -> String {
    match k {
        0 => "a first reading, its elements four times their size: finer ones follow".into(),
        1 => "a second reading, its elements twice their size, its errors against the first: \
              the reading at their own size follows".into(),
        _ => String::new(),
    }
}

/// **A scenario's picture** (`deformed::Picture`) as a host draws it: per body its kind, name and
/// solid, and flat arrays — its vertices at rest and their moves (three numbers each, to seven
/// figures), each vertex's move as a fraction of the largest, its triangles and its mesh's edges
/// (vertex indices); then why any body it falls on is not drawn, the largest move and where it
/// stands, as a reader reads it, the extent drawn, and the factor to draw at (`×200`).
pub fn picture_json(sk: &Sketch, p: &crate::deformed::Picture) -> Json {
    let fig = |v: f64| Json::Num(format!("{v:.6e}").parse().unwrap_or(v));
    let flat = |vs: &[[f64; 3]]| Json::Arr(vs.iter().flatten().map(|&v| fig(v)).collect());
    let ints = |vs: Vec<u32>| Json::Arr(vs.into_iter().map(|v| Json::Int(v as i64)).collect());
    let bodies = p.bodies.iter().enumerate().map(|(k, b)| object([
        ("kind", b.kind.into()),
        ("name", b.name.as_str().into()),
        ("solid", b.solid.map_or(Json::Null, |s| Json::Int(s as i64))),
        ("rest", flat(&b.rest)),
        ("moved", flat(&b.moved)),
        ("size", Json::Arr(p.sizes(k).into_iter().map(|v| fig(v)).collect())),
        ("triangles", ints(b.triangles.iter().flatten().copied().collect())),
        ("edges", ints(b.edges.iter().flatten().copied().collect())),
    ]));
    object([
        ("bodies", Json::Arr(bodies.collect())),
        ("words", Json::Arr(p.words.iter().map(|w| Json::Str(w.clone())).collect())),
        ("largest", p.largest.into()),
        ("largestText", p.largest_text(sk).into()),
        ("largestAt", Json::Arr(p.largest_at.map(Json::from).to_vec())),
        ("extent", p.extent.into()),
        ("scale", p.scale.into()),
    ])
}

/// **The document's load scenarios by name** (#510), in the order written: each `name` and the
/// scenario it `extends` (null for none) — what a chooser lists, read with no analysis.
pub fn scenario_names_json(scenarios: &[crate::program::Stated]) -> Json {
    Json::Arr(scenarios.iter().map(|s| object([
        ("name", s.scenario.name.as_str().into()),
        ("extends", s.scenario.extends.and_then(|b| scenarios.get(b))
            .map_or(Json::Null, |b| b.scenario.name.as_str().into())),
    ])).collect())
}

/// **Where scenario `k` of the document falls on the drawing** (`overview::scenario::marks`):
/// each mark's kind and index, its anchors, its directions and normals there, the triangles it
/// tints (nine numbers each), its size among its kind, its words and where they are drawn,
/// whether it is a requirement read at a place (`probe`), and `span`, the bytes of the line it
/// is written on in the document (an extended scenario's base's lines where its base wrote them)
/// — `null` for a line a module wrote.
pub fn scenario_marks_json(e: &crate::program::Elaborated, sk: &Sketch, k: usize) -> Json {
    use crate::overview::scenario::Kind;
    let Some(s) = e.scenarios.get(k) else { return Json::Arr(Vec::new()) };
    let span = |line: Option<&crate::program::Line>| -> Json {
        let at = line.and_then(|l| {
            let st = e.program.document_stmt(l.stmt)?;
            let crate::syntax::StmtKind::Scenario(sc) = &st.kind else { return None };
            sc.items.get(l.item).map(|i| i.span)
        });
        at.map_or(Json::Null, |sp| Json::Arr(vec![Json::Int(sp.lo as i64),
                                                  Json::Int(sp.hi as i64)]))
    };
    let v3 = |v: &[f64; 3]| Json::Arr(v.map(Json::from).to_vec());
    let vs = |vs: &[[f64; 3]]| Json::Arr(vs.iter().map(v3).collect());
    Json::Arr(crate::overview::scenario::marks(sk, s).into_iter().map(|m| {
        let line = match m.kind {
            Kind::Fixed | Kind::Pinned => s.supports.get(m.index),
            Kind::Load | Kind::Pressure | Kind::Accelerate => s.loads.get(m.index),
            Kind::Requirement => s.requirements.get(m.index),
            Kind::Plane => s.readings.get(m.index),
        };
        object([
            ("kind", m.kind.word().into()),
            ("index", Json::Int(m.index as i64)),
            ("at", vs(&m.at)),
            ("dir", vs(&m.dir)),
            ("normal", vs(&m.normal)),
            ("tint", Json::Arr(m.tint.iter().flatten().flatten().map(|&x| Json::from(x))
                .collect())),
            ("size", m.size.into()),
            ("text", m.text.as_str().into()),
            ("label", v3(&m.label)),
            ("probe", m.probe.into()),
            ("span", span(line)),
        ])
    }).collect())
}

/// **A requirement a frame answers** (#510 S0): what it is of as written, its grade, its value
/// in the document's units (`None` where there is none), the error estimated beside it (#510
/// S3, `beams::Read::errors`), whether it keeps what it states, and the sentence a report says
/// — `` scenario `lift`: deflection(tip, along: down) is 0.4mm ± 0.0012mm: claimed <= 0.5mm,
/// kept ``.
#[derive(Clone, Debug, PartialEq)]
pub struct ScenarioAnswer {
    /// Its requirement's place among the scenario's.
    pub index: usize,
    pub head: String,
    pub grade: &'static str,
    pub value: Option<f64>,
    pub error: Option<f64>,
    pub holds: Option<bool>,
    pub text: String,
}

/// Every requirement of scenario `s` its frames or its regions answer (`beams::read`,
/// `prisms::read`, in `read`), in the order written.  A claim is kept or refuted; a driving
/// deflection the drawing is solved for (#510 S1, `Stated::driven`) is said to be held or not
/// reached, its value its own row's — a region's on the mesh the row was compiled on and moved
/// with the drawing (#510 S2), which a fresh mesh of the solved drawing reads to its
/// discretisation, not to rounding; any other driving row or bound is said to hold or not, and
/// that nothing drives it yet (S3–S4).  A driven requirement is said whenever its row has a value,
/// whatever its reading answers.  What a body is made of is no scenario's: the drawing's equations
/// of integrals are said by `measure_answers`.
pub fn scenario_answers(sk: &Sketch, s: &crate::program::Stated, read: &crate::beams::Read)
    -> Vec<ScenarioAnswer>
{
    use crate::model::Grade;
    let mut out = Vec::new();
    for (k, r) in s.scenario.requirements.iter().enumerate() {
        let head = s.heads[k].clone();
        let grade = r.grade().word();
        let stated = format!("{} {}", r.compare.text(),
                             crate::beams::value_text(sk, r.output, r.value));
        // a driven requirement's value is its row's at the solved drawing
        let row = s.driven.get(k).copied().flatten().and_then(|id| sk.constraint(id)).map(|c| {
            c.residual(sk, &c.local_values(sk))[0] + r.value
        });
        let got = match (&read.answers[k], row) {
            (_, Some(v)) if v.is_finite() => Ok(v),
            (Some(got), _) => got.clone(),
            (None, _) => continue,
        };
        let error = read.errors.get(k).copied().flatten();
        let (value, holds, said) = match &got {
            Ok(v) => {
                let keeps = crate::beams::keeps(r, *v);
                let driven = s.driven.get(k).is_some_and(Option::is_some);
                let verdict = match (r.grade(), keeps) {
                    (Grade::Claim, true) => format!("claimed {stated}, kept"),
                    (Grade::Claim, false) => format!("claimed {stated}, refuted"),
                    (Grade::Driving, true) if driven => format!("driven {stated}, held"),
                    (Grade::Driving, false) if driven => format!("driven {stated}, not reached"),
                    // a filled body's drive is the native core's (#567, `DRIVES_FILLED`)
                    (Grade::Driving, holds) if natively(sk, &s.scenario, r) => {
                        let holds = if holds { "holds" } else { "does not hold" };
                        format!("stated {stated}, which {holds}; `solventc` drives it, the page \
                                 does not: a filled body's drive solves its mesh at every step")
                    }
                    (_, true) => format!("stated {stated}, which holds; nothing drives it yet"),
                    (_, false) => format!("stated {stated}, which does not hold; nothing drives \
                                           it yet"),
                };
                let mut v_text = crate::beams::value_text(sk, r.output, *v);
                if let Some(e) = error {
                    v_text = format!("{v_text} {}", crate::beams::error_text(sk, r.output, e));
                }
                (Some(*v), Some(keeps), format!("{head} is {v_text}: {verdict}"))
            }
            Err(why) => (None, None, format!("{head} has no answer: {why}")),
        };
        let text = format!("scenario `{}`: {said}", s.scenario.name);
        let text = if r.grade() == Grade::Claim { as_drawn(sk, &text) } else { text };
        let error = value.and(error);
        out.push(ScenarioAnswer { index: k, head, grade, value, error, holds, text });
    }
    out
}

/// Whether requirement `r` of scenario `sc` is a deflection of a filled body that the native core
/// drives and this one does not (#567, `bodies::DRIVES_FILLED`): the page's.
fn natively(sk: &Sketch, sc: &crate::model::Scenario, r: &crate::model::Requirement) -> bool {
    !crate::bodies::DRIVES_FILLED && r.output == crate::model::Output::Deflection
        && r.along.is_some() && crate::bodies::of_filled(sk, sc, &r.of)
}

/// **What an equation of integrals the drawing states comes to** (§6.25,
/// `program::MeasureStated`), read on the solved drawing (`measured::read`) — its left, the error
/// beside it, whether it holds and the sentence, called by the word's use that stated it: ``
/// mass(10kg) arm: 10 kg ± 0 kg == 10 kg: driven, held ``, `` mass(<= 1kg) plank: 0.85 kg ±
/// 0.0001 kg <= 1 kg: claimed, kept ``; a claim nearer its bound than the gaps in a file's body
/// can hide is undecided, its `holds` none (#993).  A stated one's left is its row's (its residual plus its
/// right), what the solve held; a claim's is the reading's.  No scenario's: what a body is made of
/// answers no load.
pub fn measure_answers(sk: &Sketch, measures: &[crate::program::MeasureStated])
    -> Vec<ScenarioAnswer>
{
    // equations over the same bodies read one filling of them
    let mut fills = crate::measured::Fills::default();
    measures.iter().enumerate().filter_map(|(k, ms)| {
        let m = sk.measured.get(ms.index)?;
        let head = ms.head.clone();
        let grade = if m.claim { "claim" } else { "driving" };
        let (value, error, holds, text) = match crate::measured::read_in(sk, m, &mut fills) {
            Ok(mut a) => {
                // a driven equation's left as its row reads it, where it has one there
                let row = ms.driven.and_then(|id| sk.constraint(id))
                    .map(|c| c.residual(sk, &c.local_values(sk))[0] + a.rhs)
                    .filter(|v| v.is_finite());
                if let Some(v) = row {
                    a.lhs = v;
                }
                let keeps = crate::measured::keeps(m, &a);
                // a claim within what a file's own gaps can hide is said to be neither
                let told = !m.claim || crate::measured::told(&a);
                let how = if m.claim { "claimed" } else { "driven" };
                let verdict = match (m.claim, keeps) {
                    _ if !told => "undecided within what the gaps between its faces can hide",
                    (true, true) => "kept",
                    (true, false) => "refuted",
                    (false, true) => "held",
                    (false, false) => "not reached",
                };
                let mut said = crate::measured::value_text(sk, m, a.lhs);
                if let Some(e) = a.error {
                    said = format!("{said} {}", crate::measured::error_text(sk, m, e));
                }
                let text = format!("{head}: {said} {} {}: {how}, {verdict}", m.compare.text(),
                                   crate::measured::value_text(sk, m, a.rhs));
                (Some(a.lhs), a.error, told.then_some(keeps), text)
            }
            Err(why) => (None, None, None, format!("{head} has no answer: {why}")),
        };
        let text = if m.claim { as_drawn(sk, &text) } else { text };
        Some(ScenarioAnswer { index: k, head, grade, value, error, holds, text })
    }).collect()
}

/// **`measure_answers` as JSON**: per equation of integrals stated, in the order written, its
/// `requirement` (what a report calls it), `grade` (`driving` or `claim`), `value`, `error`,
/// `holds` and `text`.
pub fn measures_json(sk: &Sketch, measures: &[crate::program::MeasureStated]) -> Json {
    Json::Arr(measure_answers(sk, measures).into_iter().map(|a| object([
        ("index", Json::Int(a.index as i64)),
        ("requirement", a.head.as_str().into()),
        ("grade", a.grade.into()),
        ("value", a.value.map_or(Json::Null, Json::from)),
        ("error", a.error.map_or(Json::Null, Json::from)),
        ("holds", a.holds.map_or(Json::Null, Json::from)),
        ("text", a.text.as_str().into()),
    ])).collect())
}

/// **A value given for a run over the one the document writes** (#656): `set checks := 1 (the
/// document writes 0)`, said before anything else of the document, so a report pasted elsewhere
/// says how it was run.
pub fn rebound_text(r: &crate::edit::Rebound) -> String {
    format!("set {} := {} (the document writes {})", r.name, r.value, r.written)
}

/// **`rebound_text` as JSON** (#656): per value given, in the order given, its name, what the
/// run read and what the document writes.
pub fn rebound_json(rebound: &[crate::edit::Rebound]) -> Json {
    Json::Arr(rebound.iter().map(|r| object([
        ("name", r.name.as_str().into()),
        ("value", r.value.as_str().into()),
        ("written", r.written.as_str().into()),
        ("text", rebound_text(r).into()),
    ])).collect())
}

/// **A number the document names, as a reader is told it** (#596): `torque = 0.0864 N·m`, to
/// `READING_SIG` figures in the unit it reads in (`Dim::reading`).
pub fn value_text(units: crate::units::Units, name: &str, v: &crate::flatten::Valued) -> String {
    format!("{name} = {}", v.dim.reading(v.value, units, crate::expr::READING_SIG))
}

/// **A claim over values, judged** (#596): `claim torque >= 2Nm — refuted: torque = 0.0864 N·m`,
/// what it says, whether it is a theorem or refuted (a value is worked out before the solve, so
/// it is never consuming), and each value it reads.
pub fn value_claim_text(units: crate::units::Units, c: &crate::flatten::ValueClaimed) -> String {
    if let Some(v) = &c.within {
        return within_text(units, &c.text, v, &[], &Ok(c.drawn), &c.reads);
    }
    let verdict = if c.holds { "theorem" } else { "refuted" };
    let reads: Vec<String> = c.reads.iter().map(|(n, v)| value_text(units, n, v)).collect();
    if reads.is_empty() {
        format!("claim {} — {verdict}", c.text)
    } else {
        format!("claim {} — {verdict}: {}", c.text, reads.join(", "))
    }
}

/// What a claim not judged over the drawing's limits says of itself (#1898).
pub const DRAWN_ONLY: &str = "as drawn only";

/// Whether a drawing reads a number with limits: known to it, or, of one read back from data, in its
/// dimensions.
fn toleranced(sk: &Sketch) -> bool { !(sk.limits.is_empty() && sk.varied.is_empty()) }

/// `text`, a claim's verdict read at the drawing alone, saying so where the drawing has numbers with
/// limits (#1898): no size but the one stated was asked of.
pub fn as_drawn(sk: &Sketch, text: &str) -> String {
    if !toleranced(sk) { text.to_string() } else { format!("{text} ({DRAWN_ONLY})") }
}

/// `claim`, a claim's verdict as JSON, saying so as `as_drawn` does: `asDrawnOnly`, there only
/// where the drawing has numbers with limits.
pub fn as_drawn_json(sk: &Sketch, mut claim: Json) -> Json {
    if !toleranced(sk) { return claim; }
    for key in ["text", "line"] {
        let said = claim.get(key).map(|t| as_drawn(sk, t.as_str()));
        if let Some(said) = said { claim.set(key, said.into()); }
    }
    claim.set("asDrawnOnly", true.into());
    claim
}

/// The most sizes a claim's line names before it counts the rest.
const SIZES: usize = 8;

/// **A claim judged over every size within the limits** (#1898): `claim distance(a, b, along: d) >=
/// 0.05mm — fails within the limits at bore = 25mm, shaft = 25.022mm: distance(a, b, along: d) =
/// -0.022 mm; as drawn it holds: …`.  `at` is what is measured there and `reads` what it is drawn as.
fn within_text(
    units: crate::units::Units,
    text: &str,
    verdict: &crate::expr::limits::Verdict,
    at: &[(String, crate::flatten::Valued)],
    drawn: &Result<bool, String>,
    reads: &[(String, crate::flatten::Valued)],
) -> String {
    use crate::expr::limits::Verdict;
    let said = |v: &[(String, crate::flatten::Valued)]| v.iter()
        .map(|(n, v)| value_text(units, n, v)).collect::<Vec<_>>().join(", ");
    let sizes = |s: &crate::expr::limits::Sizes| {
        let mut out: Vec<String> = s.values().take(SIZES).map(|(l, off)| {
            let (name, value) = size_said(units, l, *off);
            format!("{name} = {value}")
        }).collect();
        if s.len() > SIZES { out.push(format!("and {} more", s.len() - SIZES)); }
        out.join(", ")
    };
    let there = |lead: &str, s: &crate::expr::limits::Sizes| match (s.is_empty(), at.is_empty()) {
        (true, _) => String::new(),
        (false, true) => format!("{lead} at {}", sizes(s)),
        (false, false) => format!("{lead} at {}: {}", sizes(s), said(at)),
    };
    let found = match verdict {
        Verdict::Holds(s) => format!("holds for every size within the limits{}",
                                     there(", nearest to failing", s)),
        Verdict::Fails(s) => format!("fails within the limits{}", there("", s)),
        Verdict::Unsettled(why) => format!("no answer within the limits: {why}"),
    };
    let drawn = match drawn {
        Ok(true) => "it holds".to_string(),
        Ok(false) => "it fails".to_string(),
        Err(why) => format!("no answer: {why}"),
    };
    let reads = if reads.is_empty() { String::new() } else { format!(": {}", said(reads)) };
    format!("claim {text} — {found}; as drawn {drawn}{reads}")
}

/// A number with limits as a person names it, and its size `off` from what is stated.
fn size_said(units: crate::units::Units, l: &crate::expr::Limits, off: f64) -> (String, String) {
    let name = l.called().map_or_else(|| l.text(units), crate::program::public_path);
    (name, crate::expr::limits::said(l.stated + off, units))
}

/// **The limits no claim is judged over** (#1898), said so: a fit drawn and not claimed is not
/// judged.  Nothing where a claim has no answer, whose numbers are not known.
pub fn unread_limits_text(
    sk: &Sketch,
    values: &[crate::flatten::ValueClaimed],
    measured: &[crate::program::MeasuredJudged],
) -> Option<String> {
    use crate::expr::limits::Verdict;
    let open = |v: Option<&Verdict>| matches!(v, Some(Verdict::Unsettled(_)));
    if values.iter().any(|c| open(c.within.as_ref()))
        || measured.iter().any(|c| open(c.within.as_ref().map(|w| &w.verdict))) {
        return None;
    }
    let read: std::collections::BTreeSet<&str> = values.iter().map(|c| &c.limits)
        .chain(measured.iter().filter_map(|c| c.within.as_ref()).map(|w| &w.limits))
        .flatten().map(String::as_str).collect();
    let mut left: Vec<String> = sk.limits.values().filter(|l| !read.contains(l.name.as_str()))
        .map(|l| l.called().map_or_else(|| l.text(sk.units), crate::program::public_path)).collect();
    if left.is_empty() { return None; }
    let more = left.len().saturating_sub(SIZES);
    left.truncate(SIZES);
    let more = if more > 0 { format!(" and {more} more") } else { String::new() };
    Some(format!("limits no claim is judged over: {}{more}", left.join(", ")))
}

/// What `within_text` says, as JSON: whether it `holds` (`null` where there is no answer), the
/// `sizes` nearest to failing by name, what it `reads` there, and whether it holds `asDrawn`.
fn within_json(
    units: crate::units::Units,
    verdict: &crate::expr::limits::Verdict,
    at: &[(String, crate::flatten::Valued)],
    drawn: &Result<bool, String>,
) -> Json {
    use crate::expr::limits::Verdict;
    let (holds, sizes) = match verdict {
        Verdict::Holds(s) => (Json::Bool(true), Some(s)),
        Verdict::Fails(s) => (Json::Bool(false), Some(s)),
        Verdict::Unsettled(_) => (Json::Null, None),
    };
    let sizes = sizes.into_iter().flat_map(|s| s.values()).map(|(l, off)| {
        let (name, value) = size_said(units, l, *off);
        (name, Json::from(value.as_str()))
    }).collect();
    object([
        ("holds", holds),
        ("sizes", Json::Obj(sizes)),
        ("reads", values_json(units, at.iter().map(|(n, v)| (n, v)))),
        ("asDrawn", drawn.as_ref().map_or(Json::Null, |h| Json::Bool(*h))),
    ])
}

/// **`value_text` as JSON** (#596): each name to its `value` in the unit it reads in, that
/// `unit` (empty for a plain number), its `dim` and its `text`.
pub fn values_json<'v>(
    units: crate::units::Units,
    values: impl IntoIterator<Item = (&'v String, &'v crate::flatten::Valued)>,
) -> Json {
    Json::Obj(values.into_iter().map(|(name, v)| {
        let (value, unit) = v.dim.read_in(v.value, units);
        (name.clone(), object([
            ("value", value.into()),
            ("unit", unit.as_str().into()),
            ("dim", v.dim.name().into()),
            ("text", value_text(units, name, v).into()),
        ]))
    }).collect())
}

/// **A claim over measurements, judged after the solve** (#940): `claim length(post) <= 96" —
/// holds: length(post) = 90 in`, what it says, whether it holds where the drawing solved to, and
/// each measurement and value it reads; or why it has no answer there.  One judged over a sweep
/// (#74) says where, and at how many places: `claim every t: distance(toe, ground) <= 2mm —
/// refuted at t = 90 deg, read at 166 places and refined: …`.
pub fn measured_claim_text(units: crate::units::Units, c: &crate::program::MeasuredJudged)
    -> String
{
    if let Some(w) = &c.within {
        return within_text(units, &c.text, &w.verdict, &w.at, &w.drawn, &c.reads);
    }
    let text = measured_as_drawn(units, c);
    if c.drawn_only { format!("{text} ({DRAWN_ONLY})") } else { text }
}

/// A claim over measurements judged where the drawing solved to, or along its sweep.
fn measured_as_drawn(units: crate::units::Units, c: &crate::program::MeasuredJudged) -> String {
    let reads: Vec<String> = c.reads.iter().map(|(n, v)| value_text(units, n, v)).collect();
    let (over, at) = c.swept.as_ref().map_or_else(Default::default, |s| {
        let at = value_text(units, &s.over, &s.at);
        let worst = if matches!(c.holds, Ok(true)) { ", its least room" } else { "" };
        (format!("every {}{}: ", s.over, crate::follow::held_text(&s.held)),
         (format!(" at {at}, read at {} places and refined", s.samples),
          format!(", read at {} places and refined{worst} at {at}", s.samples)))
    });
    match &c.holds {
        Ok(true) => format!("claim {over}{} — holds{}: {}", c.text, at.1, reads.join(", ")),
        Ok(false) => format!("claim {over}{} — refuted{}: {}", c.text, at.0, reads.join(", ")),
        Err(why) => format!("claim {over}{} — no answer{}: {why}", c.text, at.0),
    }
}

/// **A claim over a set of faces, judged after the solve** (#993): `claim every b in bores.faces:
/// radius(b) >= 3mm — refuted by `part.drill.hole` (and 2 faces more), of 4 faces: radius(b) =
/// 2.5 mm`, each face that breaks it counted and the first said with what it measures.  Of a body a
/// sweep cuts, whose cut faces are fitted, with the tolerance they are read to (#1974).
pub fn face_claim_text(units: crate::units::Units, c: &crate::program::FacesJudged) -> String {
    let faces = |n: usize| if n == 1 { "one face".to_string() } else { format!("{n} faces") };
    let to = c.within.map(|d| format!(", read to {} {}",
        crate::expr::reading(crate::constraints::SpecKind::Length, d), units.name())).unwrap_or_default();
    match &c.holds {
        Err(why) => format!("claim {} — no answer: {why}", c.text),
        Ok(true) if c.of == 0 => format!("claim {} — holds: there is no face to ask it of", c.text),
        Ok(true) => format!("claim {} — holds of {}{to}", c.text, faces(c.of)),
        Ok(false) => {
            let more = match c.broken.len() - 1 {
                0 => String::new(),
                n => format!(" (and {} more)", faces(n)),
            };
            let reads: Vec<String> = c.reads.iter().map(|(text, v)| match v {
                Some(v) => value_text(units, text, v),
                None => format!("it has no {text}"),
            }).collect();
            format!("claim {} — refuted by {}{more}, of {}{to}{}{}", c.text,
                    crate::vocab::face_quoted(&c.broken[0]), faces(c.of),
                    if reads.is_empty() { "" } else { ": " }, reads.join(", "))
        }
    }
}

/// **`face_claim_text` as JSON** (#993): per claim over a set of faces, in the order walked, its
/// `claim` as written, `holds` (`null` where it has no answer, said in `why`), how many faces it
/// was asked `of`, those `broken` by name, what it `reads` of the first of them and its `text`; of a body a sweep
/// cuts, how far off its surface a face may have been `read_to`.
pub fn face_claims_json(units: crate::units::Units, claims: &[crate::program::FacesJudged])
    -> Json
{
    Json::Arr(claims.iter().map(|c| {
        let mut o = object([
            ("claim", c.text.as_str().into()),
            ("holds", c.holds.as_ref().map_or(Json::Null, |h| Json::Bool(*h))),
            ("of", c.of.into()),
            ("broken", Json::Arr(c.broken.iter()
                .map(|f| crate::program::public_path(f).as_str().into()).collect())),
            ("reads", values_json(units, c.reads.iter()
                .filter_map(|(n, v)| Some((n, v.as_ref()?))))),
            ("text", face_claim_text(units, c).into()),
        ]);
        if let Err(why) = &c.holds { o.set("why", why.as_str().into()); }
        if let Some(d) = c.within { o.set("read_to", Json::Num(d)); }
        o
    }).collect())
}

/// **`measured_claim_text` as JSON** (#940): per claim over measurements, in the order walked,
/// its `claim` as written, `holds` (`null` where it has no answer, said in `why`), what it
/// `reads` (`values_json`'s fields) and its `text`.
pub fn measured_claims_json(units: crate::units::Units, claims: &[crate::program::MeasuredJudged])
    -> Json
{
    Json::Arr(claims.iter().map(|c| {
        let mut o = object([
            ("claim", c.text.as_str().into()),
            ("holds", c.holds.as_ref().map_or(Json::Null, |h| Json::Bool(*h))),
            ("reads", values_json(units, c.reads.iter().map(|(n, v)| (n, v)))),
            ("text", measured_claim_text(units, c).into()),
        ]);
        if let Err(why) = &c.holds { o.set("why", why.as_str().into()); }
        if let Some(w) = &c.within {
            o.set("within", within_json(units, &w.verdict, &w.at, &w.drawn));
        }
        // the sample it is reported at, where it was judged over a sweep (#74)
        if let Some(s) = &c.swept {
            o.set("at", values_json(units, [(&s.over, &s.at)]));
            o.set("samples", s.samples.into());
            set_held(&mut o, &s.held);
        }
        o
    }).collect())
}

/// **The margin proved of a claim that holds** (§9.7, #61), as a report says it beside the claim:
/// two figures, rounded up, so what is printed is proved too, and none finer than the doubles the
/// drawing's numbers are.
pub fn certified_text(margin: f64) -> String {
    let margin = margin.max(1e-16);
    let shown = |m: f64| format!("{m:.1e}");
    let mut s = shown(margin);
    // the nearest two figures may be under it: the next two are not
    if s.parse::<f64>().is_ok_and(|v| v < margin) {
        let unit = 0.1 * 10f64.dpowi(margin.dlog10().floor() as i32);
        s = shown(s.parse::<f64>().unwrap_or(margin) + unit);
    }
    format!("certified to {s}")
}

/// **What a claim certified over solids rests on** (§9.8, #61), said once beneath the claims where
/// one is: what is proved, and what is taken as the kernel built it.
pub fn certified_solids_text(claims: &[crate::diagnose::SolidVerdict]) -> Option<&'static str> {
    let mut certified = claims.iter().filter(|v| matches!(v.certified(), Some(Ok(_)))).peekable();
    certified.peek()?;
    // (one its solids' boxes settled was not measured, #1888)
    let boxed = certified.any(|v| v.measurement().is_some_and(|m| m.at_least().is_some()));
    Some(if boxed {
        "certified to X: the two solids are at most X nearer than measured, or than their boxes are \
         said to stand apart, where the drawing's equations hold exactly. This assumes the kernel \
         found the right faces of each."
    } else {
        "certified to X: the two solids are at most X nearer than measured, where the drawing's \
         equations hold exactly. This assumes the kernel found the right faces of each."
    })
}

/// **`value_claim_text` as JSON** (#596): per claim over values, in the order walked, its
/// `claim` as written, `holds`, the `values` it reads (`values_json`) and its `text`.
pub fn value_claims_json(units: crate::units::Units, claims: &[crate::flatten::ValueClaimed])
    -> Json
{
    Json::Arr(claims.iter().map(|c| {
        let mut o = object([
            ("claim", c.text.as_str().into()),
            ("holds", c.holds.into()),
            ("values", values_json(units, c.reads.iter().map(|(n, v)| (n, v)))),
            ("text", value_claim_text(units, c).into()),
        ]);
        if let Some(v) = &c.within {
            if matches!(v, crate::expr::limits::Verdict::Unsettled(_)) { o.set("holds", Json::Null); }
            o.set("within", within_json(units, v, &[], &Ok(c.drawn)));
        }
        o
    }).collect())
}

/// **The parameters a drawing declares** (#398 L), for a timeline: each by name, what it is and
/// the interval it runs over, its ends in the units a person reads (degrees for an angle) and as
/// read, and whether the drawing itself reads it (`follow::runs`), so that there is something to
/// play.  No march: that is `parameter_json`'s, asked of one parameter.
pub fn parameters_json(sk: &Sketch) -> Json {
    Json::Arr(sk.parameters.values().map(|p| {
        let at = |v: f64| Json::from(crate::follow::reading(p, v, sk.units));
        object([
            ("name", p.name.as_str().into()),
            ("dim", p.dim.name().into()),
            ("from", p.from.into()),
            ("to", p.to.into()),
            ("fromText", at(p.from)),
            ("toText", at(p.to)),
            ("read", crate::follow::runs(sk, &p.name).into()),
        ])
    }).collect())
}

/// **What was held while another parameter ran** (`follow::held_beside`, #1548), as every report
/// over a parameter carries it: `held`, each by `name`, with where it stood `at` and that as `text`,
/// and `run` true of one a body runs over whole.  Not there where nothing was held.
fn set_held(o: &mut Json, held: &[crate::follow::Held]) {
    if held.is_empty() { return }
    o.set("held", Json::Arr(held.iter().map(|h| object([
        ("name", h.name.as_str().into()),
        ("at", h.at.into()),
        ("text", h.text.as_str().into()),
        ("run", h.run.into()),
    ])).collect()));
}

/// **How a drawing runs over its declared parameter `name`** (#398 L), for a timeline: followed
/// (`follow::followed`, remembered), from where and how far it reached and, where the march
/// stopped short, the singular instant and what it is — every reading in the core's words,
/// `parameter_text` the whole of it — or why it is not followed.
pub fn parameter_json(sk: &Sketch, name: &str) -> Json {
    let followed = crate::follow::followed(sk, name);
    let text = parameter_text(sk, name);
    match followed.as_ref() {
        Err(why) => object([
            ("name", name.into()),
            ("followed", false.into()),
            ("why", why.as_str().into()),
            ("text", text.into()),
        ]),
        Ok(f) => {
            let at = |v: f64| Json::from(crate::follow::reading(&f.over, v, sk.units));
            let singular = f.singular.map_or(Json::Null, |s| object([
                ("at", s.at.into()),
                ("kind", match s.kind {
                    crate::follow::Kind::Limit => "limit",
                    crate::follow::Kind::Branch => "branch",
                }.into()),
                ("text", s.text(&f.over, sk.units).into()),
            ]));
            let mut o = object([
                ("name", name.into()),
                ("followed", true.into()),
                ("from", f.over.from.into()),
                ("reached", f.reached().into()),
                ("reachedText", at(f.reached())),
                ("singular", singular),
                ("text", text.into()),
            ]);
            set_held(&mut o, &crate::follow::held_beside(sk, name));
            o
        }
    }
}

/// **Where everything the source names has landed** (issue #48, item 3).
///
/// A report that says how many freedoms a drawing has and which statements fight, and never
/// where anything *is*, leaves the one question a reader without a picture asks most — and
/// answers it, if at all, by writing a claim and reading whether it is refuted.  The numbers are
/// already here: this is a **serialisation**, not a reading.  `EntKind::scalar_names` spells an
/// entity's scalars in `entity_params` order and `Sketch::entity_params` gives that same list as
/// parameters, so the two zip and nothing here learns what a circle is made of; a kind that
/// spells no scalars (a spline, a curve) contributes none, its control points being named points
/// of their own.
///
/// Keyed by **every** name the source calls the thing (`SourceMap::names`) — a declaration, under
/// the prefixes of the instance and the block copy it was elaborated in, which is the name a
/// diagnostic already uses and a reader already writes.  A formal is not a second key: aliasing
/// makes one entity of two names, so the entity answers under the name it was *declared* with,
/// wherever the caller wrote it.  A plane's axes and normal (`f.u.x` … `f.n.z`) are the numbers
/// here the sketch does not hold as Params: read off its axes by `Sketch::basis`, because how a
/// plane turns is what a reader asks for, and its axes' Params are another entity's.
///
/// Sorted and deduplicated by name, so a report is stable and a reader can find a name in it.
pub fn positions(sk: &Sketch, map: &crate::program::SourceMap) -> Vec<(String, f64)> {
    positions_where(sk, map, &|_| true)
}

/// `positions`, a solid read only where `asked` takes one of its names: a solid is evaluated to
/// report its volume, and one nobody asks about (a construction sweep, meshed from its field) need
/// not be.  `asked` is asked of a solid's key and of the name the report publishes it by
/// (`published`): a repeated block's solid is asked for as it is written, `post[0]` (#387).
pub fn positions_where(sk: &Sketch, map: &crate::program::SourceMap, asked: &dyn Fn(&str) -> bool) -> Vec<(String, f64)> {
    let asked = &|n: &str| asked_by(n, asked);
    let mut out: std::collections::BTreeMap<String, f64> = Default::default();
    // a mirrored body's entity is published as its image, which goes by its name (#578)
    let images = sk.images();
    for (&e, names) in &map.names {
        let e = images.of.get(&e).copied().unwrap_or(e);
        let params = sk.entity_params(e);
        for n in names {
            let Some(scalars) = sk.scalar_names(e, n) else { continue };
            if scalars.len() != params.len() {
                continue;
            }
            for (name, &p) in scalars.iter().zip(params.iter()) {
                out.insert(name.clone(), sk.params[p as usize].value);
            }
            // **and where a point stands in space** (#904 B9), where its own numbers are read in a
            // plane or a frame other than the front at the origin: asked of the name alone, as
            // the table with none asked is every number the drawing holds
            if let Some(w) = placed(sk, e).filter(|_| asked(n)) {
                for (axis, x) in ["x", "y", "z"].iter().zip(w) {
                    out.insert(format!("{n}.world.{axis}"), x);
                }
            }
            // **and how long a line or an arc is** (#940), in space, as `length(l)` measures it
            if matches!(e.kind, crate::model::EntKind::Line | crate::model::EntKind::Arc) {
                if let Some(l) = crate::program::length(sk, e) {
                    out.insert(format!("{n}.length"), l);
                }
            }
            // **and how a plane turns in space**: its axes and its normal, as the solve left them
            // (where it stands is its own `x`, `y`, `z`, above)
            if e.kind == crate::model::EntKind::Frame {
                let b = sk.basis(e.i());
                for (key, w) in [("u", b.u), ("v", b.v), ("n", b.normal())] {
                    for (axis, x) in ["x", "y", "z"].iter().zip(w) {
                        out.insert(format!("{n}.{key}.{axis}"), x);
                    }
                }
            }
        }
    }
    // **and the unknowns the source names that no entity owns**: a free variable (`w` in
    // `distance(w)`, a formal a drawn instance left unbound, `leg.h`) and a place two contacts
    // share (`t == s`) are answers the solve gives by name, in the units the source writes them
    for (name, &p) in &sk.free_vars {
        if !sk.params[p as usize].fixed {
            out.insert(name.clone(), sk.params[p as usize].value);
        }
    }
    // **and each developable panel and each pattern laid from one** (#645): how many rulings the
    // panel is read by at the report's tolerance, whether it closes, its area; each laid rail's
    // length, the pattern's area and the box it stands in, in its plane
    for p in sk.panels.iter().filter(|p| asked(&p.name)) {
        let Ok(panel) = p.built(sk) else { continue };
        let fans = panel.pieces().iter().filter(|q| q.0 != crate::developable::Piece::Smooth).count();
        out.insert(format!("{}.rulings", p.name),
                   panel.stations(crate::curve::flatness(crate::solid::REPORT_UNIT)).len() as f64);
        out.insert(format!("{}.closed", p.name), f64::from(u8::from(panel.closed())));
        out.insert(format!("{}.fans", p.name), fans as f64);
        out.insert(format!("{}.area", p.name), panel.area());
    }
    for i in 0..sk.curves.len() {
        let crate::model::CurveBody::Developed(dev) = &sk.curve_defs[sk.curves[i].def as usize].body
        else { continue };
        if dev.which != 0 { continue; }
        let r = EntRef::new(crate::model::EntKind::Curve, i);
        let Some(names) = map.names.get(&r) else { continue };
        let flats: Vec<&str> = names.iter().filter_map(|n| n.strip_suffix(".a"))
            .filter(|n| asked(n)).collect();
        if flats.is_empty() { continue; }
        let Some(built) = sk.development_of(i) else { continue };
        let Ok(dev) = built.as_ref() else { continue };
        // the canonical laying turned to the bearing from `f` to `g` and moved to `f`
        let place = |e: &EntRef| { let (x, y) = sk.point_xy(e.i()); [x, y] };
        let (f, g) = match sk.curves[i].args.as_slice() {
            [f, g] => (place(f), place(g)),
            _ => continue,
        };
        let (s, c) = (g[1] - f[1]).datan2(g[0] - f[0]).dsin_cos();
        let pts: Vec<[f64; 2]> = dev.outline(64).into_iter()
            .map(|p| [f[0] + c * p[0] - s * p[1], f[1] + s * p[0] + c * p[1]]).collect();
        let [la, lb, area] = dev.measures();
        let lengths = [la, lb];
        for n in flats {
            out.insert(format!("{n}.a.length"), lengths[0]);
            out.insert(format!("{n}.b.length"), lengths[1]);
            out.insert(format!("{n}.area"), area);
            if !pts.is_empty() {
                for (k, axis) in ["x", "y"].iter().enumerate() {
                    out.insert(format!("{n}.bounds.{axis}0"),
                               pts.iter().map(|p| p[k]).fold(f64::INFINITY, f64::min));
                    out.insert(format!("{n}.bounds.{axis}1"),
                               pts.iter().map(|p| p[k]).fold(f64::NEG_INFINITY, f64::max));
                }
            }
        }
    }
    // **and what a solid came to.**  The report is the reader's only picture of an object no
    // view of the sheet shows whole, so it carries what a person would measure off it: how much
    // material there is, the box it stands in, and where each of its faces is and how much of
    // it survived — a bore that ate a cap leaves a name the document still writes and no area
    // behind it, which is a fact and not an error.
    //
    // At `REPORT_UNIT`, never at the screen's: a volume is a property of the document, and one
    // that changed with the zoom would be a number nobody could quote.
    for (&e, names) in &map.names {
        if e.kind != crate::model::EntKind::Solid || !names.iter().any(|n| asked(n)) {
            continue;
        }
        // a body a file gives, untouched (#993 stage 2): its volume and its area are its B-rep's,
        // exact — what its evaluation reads them from too — and are read there; it is evaluated,
        // meshed at the report's fineness (CADGenBench 201's 435 faces some eight million facets,
        // half a minute), only where its box is asked, the one measure its facets give (it has no
        // face a path names)
        let boxed = |n: &String| ["x", "y", "z"].iter().any(|a| asked(&format!("{n}.bounds.{a}0"))
                                                       || asked(&format!("{n}.bounds.{a}1")));
        if sk.given_untouched(e.i()).is_some() && !names.iter().any(boxed) {
            let Ok(x) = sk.exact_solid(e.i()) else { continue };
            let b = &x.brep;
            let volume = if b.faces().is_empty() { 0.0 } else { crate::brep::props::volume(b) / x.mm.dpowi(3) };
            let face = |f: usize| crate::brep::props::area(b, &b.faces()[f]);
            let area = crate::par::indices(b.faces().len(), face).into_iter().sum::<f64>()
                / (x.mm * x.mm);
            for n in names {
                out.insert(format!("{n}.volume"), volume);
                out.insert(format!("{n}.area"), area);
            }
            continue;
        }
        let Ok(solid) = sk.evaluated_solid(e.i(), crate::solid::ApproximationPolicy::Report) else { continue };
        // exact wherever there is an exact build, the whole and each face alike
        let areas = solid.face_areas();
        let area = areas.iter().map(|(_, a)| a).sum();
        let shared = solid.shared_areas();
        let b = solid.world_bounds();
        // Boundary pieces retain the primitive's absolute name. Recover the route through
        // this body's operands instead of dropping the first segment of every primitive.
        for n in names {
            out.insert(format!("{n}.volume"), solid.volume());
            out.insert(format!("{n}.area"), area);
            if !b.is_empty() {
                for (k, axis) in ["x", "y", "z"].iter().enumerate() {
                    out.insert(format!("{n}.bounds.{axis}0"), b.lo[k]);
                    out.insert(format!("{n}.bounds.{axis}1"), b.hi[k]);
                }
            }
            let mut faces: std::collections::BTreeMap<String, f64> = Default::default();
            // (a face of two operands under each one's name, #1930)
            for (path, a) in areas.iter().chain(&shared) {
                if let Some(tail) = solid.face_route(path) {
                    *faces.entry(tail).or_default() += a;
                }
            }
            // a given body's face is no path a reader can write (#993 stage 2): its area is in
            // the body's
            for (tail, a) in faces {
                if crate::vocab::given_face(&format!("{n}.{tail}")).is_none() {
                    out.insert(format!("{n}.{tail}.area"), a);
                }
            }
        }
    }
    published(out)
}

/// Where point `e` stands in space (#904 B9): `None` of anything else, and of a point whose own
/// numbers say it — one in space, and one drawn in the front plane at the origin.
fn placed(sk: &Sketch, e: EntRef) -> Option<[f64; 3]> {
    if e.kind != crate::model::EntKind::Point {
        return None;
    }
    let b = match (sk.points[e.i()].z, sk.points[e.i()].chart) {
        (None, _) => sk.basis(sk.plane_of(e.i())?),
        (Some(_), chart) => sk.basis(chart? as usize),
    };
    let page = crate::plane::Basis::page();
    ((b.o, b.u, b.v) != (page.o, page.u, page.v)).then(|| sk.world_point(e.i()))
}

/// Whether `asked` takes the name `n`, by the key it is held by or by the path a reference writes
/// (`public_path`).
fn asked_by(n: &str, asked: &dyn Fn(&str) -> bool) -> bool {
    asked(n) || (n.contains('#') && asked(&crate::program::public_path(n)))
}

/// **How far past the ends of a line a point in it stands** ([0.413]): a line is the infinite line
/// (`p in l`), and keeps the two points it is drawn between, so a point past them is said so where
/// its place is asked for.  One line for each line `asked` is stated in and is off the piece of.
pub fn past_ends(sk: &Sketch, map: &crate::program::SourceMap, asked: &str) -> Vec<String> {
    use crate::{expr, space};
    let called = |e: EntRef| map.names.get(&e).into_iter().flatten()
        .any(|n| asked_by(n, &|x| x == asked));
    let mut out = BTreeSet::new();
    for c in &sk.constraints {
        if c.claim || !matches!(c.kind, CKind::PointOnLine | CKind::PointOnLine3
            | CKind::PointAlongLine | CKind::PointAlongLine3) {
            continue;
        }
        let ents = c.entities();
        let of = |k: EntKind| ents.iter().copied().find(|e| e.kind == k);
        let (Some(p), Some(l)) = (of(EntKind::Point), of(EntKind::Line)) else { continue };
        let Some(line) = map.name_of(l).filter(|_| called(p)) else { continue };
        let [a, b] = sk.line_ends(l.i());
        let at = |i: usize| sk.world_point(i);
        let run = space::distance(at(a), at(b));
        let t = space::dot(space::sub(at(p.i()), at(a)), space::sub(at(b), at(a))) / (run * run);
        let (end, past) = if t < 0.0 { (a, -t * run) } else { (b, (t - 1.0) * run) };
        // (an end, to the figures a length is read to, is in the piece; a line of no length has none)
        if !(past > 1e-6 * run) {
            continue;
        }
        let line = crate::program::public_path(line);
        let end = map.name_of(EntRef::new(EntKind::Point, end))
            .map_or_else(|| if t < 0.0 { "p1".into() } else { "p2".into() },
                         |n| crate::program::public_path(n));
        out.insert(format!("{asked} is {} past {end}, an end of `{line}`: it is in the line, and not \
                            in the piece drawn", expr::reading(SpecKind::Length, past)));
    }
    out.into_iter().collect()
}

/// **What `asked` names, where the document names nothing there**: nothing, or — an index short of
/// a nested copy's ([0.322]) — the copies it could have meant.
pub fn nothing_named(map: &crate::program::SourceMap, asked: &str) -> String {
    let names: Vec<String> = map.names.values().flatten().map(|n| crate::program::public_path(n))
        .collect();
    let why = crate::vocab::misindexed(asked, names.iter().map(String::as_str))
        .map_or(String::new(), |m| format!(": {m}"));
    format!("the source names nothing there{why}")
}

/// **A solid asked about that is not built, said** (#994): for each solid `asked` takes one of the
/// names of whose evaluation is refused, what refuses it, said under that name — where
/// `positions_where` reads no measure of it, so a reader asking for `part.volume` is told why
/// there is none rather than that nothing is named there.  Led by where in `p` the statement at
/// the root of the refusal is (`program::refusal_site`: a round its words name, else the body they are of),
/// and in the document's names, never a key (#387).
pub fn solids_refused_where(sk: &Sketch, map: &crate::program::SourceMap, p: &crate::syntax::Program,
                            asked: &dyn Fn(&str) -> bool) -> Vec<String> {
    let mut out = Vec::new();
    for (&e, names) in &map.names {
        if e.kind != crate::model::EntKind::Solid {
            continue;
        }
        let Some(n) = names.iter().find(|n| asked_by(n, asked)) else { continue };
        if let Err(why) = sk.evaluated_solid(e.i(), crate::solid::ApproximationPolicy::Report) {
            let at = crate::program::refusal_site(sk, map, p, &why).map(|(span, _)| {
                let (line, col) = crate::syntax::line_col(p.text(), span.lo);
                format!("{line}:{col}: ")
            }).unwrap_or_default();
            out.push(format!("`{}` is not built: {at}{}", crate::program::public_path(n),
                             crate::vocab::public_words(&why)));
        }
    }
    out
}

/// **The names a reader is told, as a reader writes them** (#940): a copy of a repeated block,
/// which the elaborator keys by its statement (`#53.0.c0.x`), by the path a reference writes
/// (`c0[0].x`, `public_path`), so a report survives a line moved above it.  A part the language
/// made for itself has no such path (`rail.#srun`) and is not reported, and two of one name are
/// told apart (`vocab::told_apart`).
fn published(out: std::collections::BTreeMap<String, f64>) -> Vec<(String, f64)> {
    let said = crate::vocab::told_apart(&out.keys().map(String::as_str).collect::<Vec<_>>());
    let mut kept: Vec<(String, f64)> = said.into_iter().zip(out.into_values())
        .filter_map(|(n, v)| Some((n?, v))).collect();
    kept.sort_by(|a, b| a.0.cmp(&b.0));
    kept
}

pub fn positions_json(sk: &Sketch, map: &crate::program::SourceMap) -> Json {
    Json::Obj(positions(sk, map).into_iter().map(|(n, v)| (n, Json::Num(v))).collect())
}

pub fn graph_json(g: &ConstraintGraph) -> Json {
    let edges: Vec<Json> = g
        .edges
        .iter()
        .map(|e| {
            object([
                ("kind", if e.kind == crate::cgraph::EdgeKind::Pp { "PP" } else { "PL" }.into()),
                ("a", el_json(e.a)),
                ("b", el_json(e.b)),
                ("source", e.source.map(|c| c as i64).into()),
            ])
        })
        .collect();
    let dirs: Vec<Json> = g
        .dirs
        .iter()
        .map(|d| {
            object([
                ("a", el_json(d.a)),
                ("b", el_json(d.b)),
                ("phi", d.phi.into()),
                ("source", (d.source as i64).into()),
            ])
        })
        .collect();
    object([
        ("nPoints", (g.n_points() as i64).into()),
        ("members", Json::Arr(g.members.iter().map(|m| idx(m)).collect())),
        ("lines", idx(&g.lines)),
        ("virtuals", Json::Arr(g.virtuals.iter().map(|&(a, b)| Json::Arr(vec![el_json(a), el_json(b)])).collect())),
        ("edges", Json::Arr(edges)),
        ("dirs", Json::Arr(dirs)),
        ("unsupported", ids(&g.unsupported)),
        (
            "knownRadius",
            Json::Obj(
                g.known_radius.iter().map(|(&p, &v)| (p.to_string(), Json::Num(v))).collect(),
            ),
        ),
        ("groundPoints", idx(&g.ground_points)),
        ("passive", idx(&g.passive)),
        ("summary", g.summary().into()),
    ])
}

pub fn plan_json(p: &Plan) -> Json {
    let steps: Vec<Json> = p
        .steps
        .iter()
        .map(|st| {
            object([
                ("ids", idx(&st.ids)),
                (
                    "ppp",
                    st.ppp
                        .map(|(a, b, c)| Json::Arr(vec![el_json(a), el_json(b), el_json(c)]))
                        .unwrap_or(Json::Null),
                ),
                ("branch", st.branch.map(|b| b as i64).into()),
                ("key", st.key(&p.graph).map(Json::Str).unwrap_or(Json::Null)),
                ("nPairs", (st.pairs.len() as i64).into()),
                ("nDpairs", (st.dpairs.len() as i64).into()),
            ])
        })
        .collect();
    object([
        ("leaves", (p.leaves.len() as i64).into()),
        ("steps", Json::Arr(steps)),
        ("roots", idx(&p.roots)),
        ("fullyDecomposed", p.fully_decomposed().into()),
        ("stickyBranches", p.sticky_branches.into()),
        ("summary", p.summary().into()),
        (
            "pppTriangles",
            Json::Arr(
                crate::decompose::ppp_triangles(p)
                    .iter()
                    .map(|&(a, b, c)| idx(&[a, b, c]))
                    .collect(),
            ),
        ),
    ])
}

pub fn alternatives_json(alts: &[Alternative]) -> Json {
    Json::Arr(
        alts.iter()
            .map(|a| {
                object([
                    ("u", floats(&a.u)),
                    ("distance", a.distance.into()),
                    (
                        "location",
                        a.location.map(|(x, y)| floats(&[x, y])).unwrap_or(Json::Null),
                    ),
                    ("isCurrent", a.is_current().into()),
                ])
            })
            .collect(),
    )
}

pub fn alternative_from_json(v: &Json) -> Alternative {
    Alternative {
        u: v.get("u").map(|a| a.arr().iter().map(|x| x.as_f64()).collect()).unwrap_or_default(),
        distance: v.get("distance").map(|x| x.as_f64()).unwrap_or(0.0),
        location: None,
    }
}

fn arg_json_value(a: &Arg) -> Json {
    match a {
        Arg::Ent(e) => ent_json(*e),
        Arg::Num(v) => Json::Num(*v),
        Arg::Int(v) => Json::Int(*v),
        Arg::Bool(b) => Json::Bool(*b),
        Arg::Str(s) => Json::Str(s.clone()),
        Arg::Expr(e) => Json::Num(e.value),
        Arg::Seed { value, .. } => Json::Num(*value),
        Arg::Shared { seed, .. } => seed.map_or(Json::Null, Json::Num),
        // only a sketch can say what an owned unknown currently holds; `constraint_json` does
        Arg::Param(_) => Json::Null,
    }
}

/// One constraint as the bindings see it: identity, type, spec-ordered arguments and flags.
/// An argument written as an expression is its number here, like any other dimension, with the
/// text beside it under `exprs` (attribute → text) — a proxy's `c.d` stays a number and the
/// formula is there for whoever asks.
pub fn constraint_json(sk: &Sketch, c: &Constraint) -> Json {
    let args: Vec<Json> = c
        .args
        .iter()
        .map(|a| match a {
            // a hidden unknown reads as the number it holds, like any other argument: a proxy's
            // `c.t` is the parameter's current value, and the solver moves it between edits
            Arg::Param(_) => Json::Num(a.value(sk)),
            a => arg_json_value(a),
        })
        .collect();
    let exprs: Vec<(String, Json)> = c
        .spec()
        .iter()
        .zip(&c.args)
        .filter_map(|((n, _), a)| match a {
            Arg::Expr(e) => Some((n.to_string(), Json::Str(e.text.clone()))),
            _ => None,
        })
        .collect();
    // Identity and arguments only.  This is the record both bindings rebuild their whole
    // constraint list from after every edit; a `describe` string and an `error` that evaluates
    // the kernel are work per constraint per edit that nothing above reads — `gcs_describe` and
    // `gcs_constraint_error` are there for the one constraint someone is actually looking at.
    let mut v = object([
        ("id", (c.id as i64).into()),
        ("type", c.type_name().into()),
        ("args", Json::Arr(args)),
        ("soft", c.soft.into()),
        ("intrinsic", c.is_intrinsic().into()),
        ("claim", c.claim.into()),
    ]);
    // the claim block it was written in (#460), only where there is one
    if let Some(w) = c.witness {
        v.set("witness", w.into());
    }
    if !exprs.is_empty() {
        v.set("exprs", Json::Obj(exprs));
    }
    // the dimension as the statement wrote it, where that is not its text here (`w` for a
    // `param` worked out to 100): what an editor opened on it shows, since it is what is drawn
    if let Some(w) = &c.written {
        v.set("written", Json::Str(w.clone()));
    }
    v
}

/// The document's expressions, in document order — see `expr::evaluate`.
pub fn exprs_json(sk: &mut Sketch) -> Json {
    Json::Arr(
        crate::expr::evaluate(sk)
            .into_iter()
            .map(|it| {
                object([
                    ("id", (it.id as i64).into()),
                    ("attr", it.attr.into()),
                    ("text", it.text.as_str().into()),
                    ("value", it.value.into()),
                    ("deps", Json::Arr(it.deps.iter().map(|d| Json::Str(d.clone())).collect())),
                    ("free", Json::Arr(it.free.iter().map(|d| Json::Str(d.clone())).collect())),
                    ("error", it.error.map(|e| Json::Str(e.message)).unwrap_or(Json::Null)),
                ])
            })
            .collect(),
    )
}

fn pt(p: (f64, f64)) -> Json {
    floats(&[p.0, p.1])
}

fn segs(v: &[Seg]) -> Json {
    Json::Arr(v.iter().map(|s| Json::Arr(vec![pt(s.0), pt(s.1)])).collect())
}

/// One dimension callout, ready to paint.  Everything is in world coordinates; the front end
/// maps them to the screen with the same transform it draws the geometry through.  What a click
/// on it can land on is deliberately not here: `callout::pick` answers that question in the
/// core, which keeps this payload to what is actually drawn — it is rebuilt every frame.
fn callout_json(k: &Callout) -> Json {
    object([
        ("id", (k.id as i64).into()),
        ("text", k.text.as_str().into()),
        ("anchor", pt(k.anchor)),
        ("angle", Json::Num(k.angle)),
        ("label", Json::Arr(k.label.iter().map(|&p| pt(p)).collect())),
        ("solid", segs(&k.solid)),
        ("thin", segs(&k.thin)),
        (
            "arcs",
            Json::Arr(
                k.arcs
                    .iter()
                    .map(|a| {
                        object([
                            ("c", pt(a.c)),
                            ("r", Json::Num(a.r)),
                            ("a0", Json::Num(a.a0)),
                            ("a1", Json::Num(a.a1)),
                        ])
                    })
                    .collect(),
            ),
        ),
        (
            "arrows",
            Json::Arr(
                k.arrows
                    .iter()
                    .map(|a| object([("at", pt(a.at)), ("dir", pt(a.dir))]))
                    .collect(),
            ),
        ),
    ])
}

/// Every dimensioned constraint as a drafting figure.  `unit` is the world length of one screen
/// pixel, which is what makes the stand-offs, arrowheads and characters come out the same size at
/// any zoom; `font`, `arrow` and `barb` come back so the front end draws the text and the heads
/// at exactly the size and shape the layout reserved for them.
pub fn callouts_json(sk: &Sketch, unit: f64) -> Json {
    selected_callouts_json(sk, unit, None)
}

pub fn selected_callouts_json(sk: &Sketch, unit: f64, ids: Option<&[u32]>) -> Json {
    // the view each figure is laid out in (`workspace::Views::constraint_view`): -1 the page, a
    // plane's index, -2 where its points stand in views that are not one place in space
    let views = crate::overview::workspace::Views::new(sk);
    let items: Vec<Json> = callout::layout_selected(sk, unit, ids)
        .iter()
        .map(|k| {
            let mut o = callout_json(k);
            let view = sk.constraint(k.id).map_or(Err(()), |c| views.constraint_view(sk, c));
            o.set("view", Json::Int(view_code(view)));
            o
        })
        .collect();
    object([
        ("font", Json::Num(callout::FONT_PX)),
        ("arrow", Json::Num(callout::ARROW_PX)),
        ("barb", Json::Num(callout::BARB)),
        ("items", Json::Arr(items)),
    ])
}

/// The 3D overview, projected to 2D world coordinates (`overview.rs`): the glass box the views
/// were unfolded from, and the object they are of.  `unit` sizes what is screen-constant, `az`
/// and `el` are the orbit in radians.
pub fn overview_json(sk: &Sketch, unit: f64, az: f64, el: f64, shaded: bool) -> Json {
    let s = crate::overview::scene_with(sk, unit, az, el, shaded);
    let items: Vec<Json> = s
        .items
        .iter()
        .map(|it| {
            let pts: Vec<Json> = it.pts.iter().map(|&p| pt(p)).collect();
            let mut o = object([
                ("part", Json::Str(it.what.as_str().to_string())),
                ("pts", Json::Arr(pts)),
            ]);
            // what it is drawn from, so the front end resolves style and selection through the
            // entity exactly as it does on the sheet
            if let Some(e) = it.of {
                o.set("kind", Json::Str(e.kind.as_str().to_string()));
                o.set("index", Json::Int(e.idx as i64));
            }
            // the view it belongs to, so a front end can go to that plane without working out
            // a second time which one an entity is drawn in
            if let Some(p) = it.in_plane {
                o.set("plane", Json::Int(p.idx as i64));
            }
            // how squarely a surface faces the light — a number, since which tone that is is the
            // front end's chrome.  Written only for a surface, the way a class is written only
            // when it is set
            if let Some(sh) = it.shade {
                o.set("shade", Json::Num(sh));
            }
            o
        })
        .collect();
    object([
        ("items", Json::Arr(items)),
        ("bounds", floats(&[s.bounds.0, s.bounds.1, s.bounds.2, s.bounds.3])),
    ])
}

/// **The pictures the document asked for** (§6.11), laid out and inked.
///
/// `overview_json`'s shape, and `callouts_json`'s bargain: heterogeneous records rather than a
/// fixed-width block, one call for the whole sketch, and the *ink already resolved* — so the
/// canvas strokes what it is handed and a document's own `style .hidden` rule reaches a derived
/// view with nothing added on the far side of the ABI.
pub fn derived_json(sk: &Sketch, unit: f64) -> Json {
    let items: Vec<Json> = crate::renderer::layout(sk, unit)
        .iter()
        .map(|d| {
            let mut o = object([
                ("pts", Json::Arr(d.pts.iter().map(|&p| pt(p)).collect())),
                ("of", Json::Int(d.of as i64)),
                ("solid", Json::Str(d.solid.clone())),
                ("path", Json::Str(d.path.clone())),
                ("stroke", style_json(&d.style)),
            ]);
            // written only when set, the way a class is: a reader that does not care about
            // hidden lines never has to know the word
            if d.hidden {
                o.set("hidden", Json::Bool(true));
            }
            if d.silhouette {
                o.set("silhouette", Json::Bool(true));
            }
            o
        })
        .collect();
    Json::Arr(items)
}

fn style_json(s: &crate::style::Style) -> Json {
    let mut o = object([]);
    if let Some(c) = &s.color {
        o.set("color", Json::Str(c.clone()));
    }
    if let Some(w) = s.width {
        o.set("width", Json::Num(w));
    }
    if let Some(d) = s.dash.as_ref().filter(|d| !d.is_empty()) {
        o.set("dash", floats(d));
    }
    o
}

/// **The scene in space**, for a front end with a camera of its own — `overview_json`'s shape,
/// with three numbers a point instead of two and no orbit applied, because the orbit is the
/// renderer's now.
/// A view as the workspace's wire says it: -1 the page, a plane's index, -2 none.
fn view_code(v: Result<Option<usize>, ()>) -> i64 {
    match v {
        Ok(None) => -1,
        Ok(Some(i)) => i as i64,
        Err(()) => -2,
    }
}

/// **The workspace** (`overview::workspace`), as far as it does not depend on the eye: for every
/// view, the page first and then each plane, its place (the first view on the same plane in space)
/// and the eye square on to it; and the view each point and each drawn entity stands in.  The eye's
/// maps of each view are asked apart (`workspace_maps`), being per frame where these are per edit.
pub fn workspace_json(sk: &Sketch) -> Json {
    use crate::model::EntKind;
    let views = crate::overview::workspace::Views::new(sk);
    let all: Vec<Option<usize>> = std::iter::once(None).chain((0..sk.frames.len()).map(Some)).collect();
    let places = all.iter().map(|&v| Json::Int(view_code(Ok(views.place(v))))).collect();
    let looks = all
        .iter()
        .map(|&v| {
            let (a, e) = views.look(sk, v);
            floats(&[a, e])
        })
        .collect();
    let of = |kind: EntKind, n: usize| -> Json {
        Json::Arr((0..n).map(|i| Json::Int(view_code(views.entity_view(sk, EntRef::new(kind, i))))).collect())
    };
    object([
        ("places", Json::Arr(places)),
        ("looks", Json::Arr(looks)),
        (
            "views",
            object([
                ("point", of(EntKind::Point, sk.points.len())),
                ("line", of(EntKind::Line, sk.lines.len())),
                ("circle", of(EntKind::Circle, sk.circles.len())),
                ("arc", of(EntKind::Arc, sk.arcs.len())),
                ("spline", of(EntKind::Spline, sk.splines.len())),
                ("curve", of(EntKind::Curve, sk.curves.len())),
            ]),
        ),
    ])
}

/// The entities a rubber band from `lo` to `hi` on the eye's picture plane touches, as
/// `[kind, index]` pairs.
pub fn workspace_overlapping_json(sk: &Sketch, unit: f64, az: f64, el: f64, lo: (f64, f64), hi: (f64, f64)) -> Json {
    let proj = crate::overview::workspace::Projection::new(sk, az, el);
    Json::Arr(crate::overview::workspace::overlapping(sk, &proj, lo, hi, unit).into_iter().map(ent_json).collect())
}

pub fn overview3d_json(sk: &Sketch, unit: f64, layer: crate::overview::Layer) -> Json {
    let items: Vec<Json> = crate::overview::scene3d_of(sk, unit, layer)
        .iter()
        .map(|it| {
            let pts: Vec<Json> = it
                .pts
                .iter()
                .map(|p| Json::Arr(p.iter().map(|&v| Json::Num(v)).collect()))
                .collect();
            let mut o = object([
                ("part", Json::Str(it.what.as_str().to_string())),
                ("pts", Json::Arr(pts)),
            ]);
            if let Some(e) = it.of {
                o.set("kind", Json::Str(e.kind.as_str().to_string()));
                o.set("index", Json::Int(e.idx as i64));
            }
            if let Some(p) = it.in_plane {
                o.set("plane", Json::Int(p.idx as i64));
            }
            if let Some(i) = it.set {
                o.set("set", Json::Int(i as i64));
            }
            if let Some((normals, tris)) = &it.mesh {
                let flat = normals.iter().flatten().map(|&v| Json::Num(v)).collect();
                o.set("normals", Json::Arr(flat));
                let flat = tris.iter().flatten().map(|&i| Json::Int(i as i64)).collect();
                o.set("tris", Json::Arr(flat));
            }
            o
        })
        .collect();
    Json::Arr(items)
}

/// **The sets a drawing puts points on, as its document has them** (#106), one per use in the
/// order of `Sketch::set_uses`: `[{set, name?, made?: [lo, hi], at?: [lo, hi]}…]` — the set as a
/// statement names it (`boundary(k)`), or what the use wrote where it has no name; the name in
/// that (`k`), absent for one with none; and where the document makes the set and where it states
/// the use, in its bytes, each absent where a module does.
pub fn sets_json(e: &crate::program::Elaborated, sk: &Sketch) -> Json {
    let span = |s| e.program.document_stmt(s).map(|st| {
        Json::Arr(vec![Json::Int(st.span.lo as i64), Json::Int(st.span.hi as i64)])
    });
    Json::Arr(sk.set_uses.iter().map(|u| {
        let mut o = object([("set", Json::Str(u.set.clone()))]);
        if let Some(name) = crate::overview::set_name(u) {
            o.set("name", Json::Str(name.to_string()));
            if let Some(made) = e.map.sets.get(name).and_then(|&s| span(s)) {
                o.set("made", made);
            }
        }
        let at = u.rows.iter().find_map(|&id| e.map.site_of_constraint(id));
        if let Some(at) = at.and_then(|s| span(s.stmt)) {
            o.set("at", at);
        }
        o
    }).collect())
}

/// **The model outline** (#435) over `sk`, the drawing `e` made: `[{label, kind, component?,
/// path, span?: [lo, hi], ents: [[kind, index]…], solid?, operand?, part?, places?, stands?,
/// children}…]`, the span in the document's bytes (`overview::outline`).
pub fn outline_json(e: &crate::program::Elaborated, sk: &Sketch) -> Json {
    fn node(n: &crate::overview::outline::Node) -> Json {
        let ents = n.ents.iter().map(|&e| ent_json(e)).collect();
        let mut o = object([
            ("label", Json::Str(n.label.clone())),
            ("kind", Json::Str(n.kind.as_str().to_string())),
            ("path", Json::Str(n.path.clone())),
            ("ents", Json::Arr(ents)),
        ]);
        if let Some(c) = &n.component {
            o.set("component", Json::Str(c.clone()));
        }
        if let Some(sp) = n.span {
            o.set("span", Json::Arr(vec![Json::Int(sp.lo as i64), Json::Int(sp.hi as i64)]));
        }
        if let Some(i) = n.solid {
            o.set("solid", Json::Int(i as i64));
        }
        if n.operand {
            o.set("operand", Json::Bool(true));
        }
        if n.part {
            o.set("part", Json::Bool(true));
        }
        if n.station {
            o.set("station", Json::Bool(true));
        }
        if let Some(f) = n.places {
            o.set("places", ent_json(f));
        }
        if !n.stands.is_empty() {
            o.set("stands", Json::Arr(n.stands.iter().map(|&f| ent_json(f)).collect()));
        }
        o.set("children", Json::Arr(n.children.iter().map(node).collect()));
        o
    }
    Json::Arr(crate::overview::outline::outline_with(e, sk).iter().map(node).collect())
}

pub fn constraints_json(sk: &Sketch) -> Json {
    Json::Arr(sk.constraints.iter().map(|c| constraint_json(sk, c)).collect())
}

/// The constraint-type registry: what a front end needs to build a toolbar, a constraint list and
/// a value editor without knowing any type by name.
pub fn registry_json() -> Json {
    let types: Vec<Json> = ALL_KINDS
        .iter()
        .map(|&k| {
            let spec: Vec<Json> = k
                .spec()
                .iter()
                .map(|(n, sk)| {
                    Json::Arr(vec![Json::Str(n.to_string()), Json::Str(sk.as_str().to_string())])
                })
                .collect();
            // null for an entity, and for an argument the core reads off the geometry — a
            // binding that substituted a constant for one of those would pick the branch itself
            let defaults: Vec<Json> = (0..k.spec().len())
                .map(|i| match k.spec()[i].1 {
                    s if s.is_entity() => Json::Null,
                    _ if k.infers_arg(i) => Json::Null,
                    _ => arg_json_value(&k.default_arg(i)),
                })
                .collect();
            // the words a slot will take, where it takes words: published so a front end offers
            // what the core accepts rather than keeping its own list of them (issue #48, item 4)
            let words: Vec<Json> = (0..k.spec().len())
                .map(|i| match k.words(i) {
                    Some(ws) => Json::Arr(ws.iter().map(|w| Json::Str(w.to_string())).collect()),
                    None => Json::Null,
                })
                .collect();
            // **the surface word and the wire name are different things** (spec §9.1): `name`
            // is the snake_case identifier the binding keys on and the JSON export writes, and
            // is unchanged; the operator is new information beside it, published once so that
            // no binding learns the grammar.
            let (word, fixity) = match k.operator() {
                Some((w, f)) => (Json::Str(w.to_string()), Json::Str(f.as_str().to_string())),
                None => (Json::Null, Json::Null),
            };
            object([
                ("name", k.name().into()),
                ("operator", word),
                ("fixity", fixity),
                // how many of the leading spec slots are the operator's *operands*; the rest is
                // what goes in its parentheses
                ("operands", Json::Int(k.spec().iter().take_while(|(_, s)| s.is_entity()).count().min(2) as i64)),
                ("spec", Json::Arr(spec)),
                ("defaults", Json::Arr(defaults)),
                ("words", Json::Arr(words)),
                ("soft", k.soft_by_default().into()),
                ("commutative", k.commutative().into()),
                // -1 for a curve contact: its kernel is the curve *definition's*, so there is no
                // one id to publish and a binding has nothing to do with the number anyway — and
                // for a kind whose kernel is built at its operands' width (a spline's length)
                (
                    "kernel",
                    match k {
                        k if k.family_kernel().is_some() || k.built() => Json::Int(-1),
                        _ => (k.kernel() as i64).into(),
                    },
                ),
            ])
        })
        .collect();
    let kernels: Vec<Json> = KERNELS
        .iter()
        .map(|k| {
            object([
                ("name", k.name.into()),
                ("nRes", (k.n_res as i64).into()),
                ("nPar", (k.n_par as i64).into()),
                ("nConst", (k.n_const as i64).into()),
            ])
        })
        .collect();
    // which regular tangency two things touching at a held point mean (#5): every entry of
    // `constraints::tangency_at` between kinds, each side's end by its word (`null` its rim), so
    // a front end that finds a contact asks the core's table instead of keeping a copy of it
    let mut forms = Vec::new();
    let sides = |k: EntKind| {
        let mut ends = vec![None];
        if let Some(e) = k.ends() {
            ends.extend([Some(e.entry), Some(e.exit)]);
        }
        ends.into_iter().map(move |end| (k, Touch { kind: Some(k), end }))
    };
    for (ka, a) in EntKind::ALL.iter().flat_map(|&k| sides(k)) {
        for (kb, b) in EntKind::ALL.iter().flat_map(|&k| sides(k)) {
            let Some(t) = tangency_at(a, b) else { continue };
            let Some(kind) = t.kind(ka, kb) else { continue };
            forms.push(object([
                ("a", ka.as_str().into()),
                ("aEnd", a.end.and_then(|e| ka.end_name(e)).into()),
                ("b", kb.as_str().into()),
                ("bEnd", b.end.and_then(|e| kb.end_name(e)).into()),
                ("type", kind.name().into()),
                ("swap", t.swap.into()),
                ("at", t.at.into()),
            ]));
        }
    }
    object([
        ("types", Json::Arr(types)),
        ("kernels", Json::Arr(kernels)),
        ("tangencyAt", Json::Arr(forms)),
        // what a front end needs to know about the curves without knowing the degree: how many
        // control points make one, so its tool and its messages cannot drift from `spline_with`
        ("curve", object([
            ("degree", (crate::curve::DEGREE as i64).into()),
            ("minCtrl", (crate::curve::MIN_CTRL as i64).into()),
        ])),
        // the kinds the workspace draws and their bits (#678), in the order a menu lists them
        ("shown", Json::Arr(crate::model::Kinds::NAMED.iter()
            .map(|&(name, k)| object([("name", name.into()), ("bit", (k.bits() as i64).into())]))
            .collect())),
    ])
}

/// Build a constraint from `{"type": ..., "args": [...], "soft": ?, "claim": ?}`: a statement.
/// An intrinsic row is its owner's (`Sketch::rows_of`), and no record writes one.
pub fn constraint_from_json(sk: &Sketch, v: &Json) -> Result<Constraint, String> {
    let name = v.get("type").map(|t| t.as_str().to_string()).unwrap_or_default();
    let kind =
        CKind::from_name(&name).ok_or_else(|| format!("unknown constraint type: {name}"))?;
    let spec = kind.spec();
    let empty = Json::Arr(Vec::new());
    let raw = v.get("args").unwrap_or(&empty).arr();
    let mut args = Vec::with_capacity(spec.len());
    for (i, (_, k)) in spec.iter().enumerate() {
        let a = raw.get(i).unwrap_or(&Json::Null);
        args.push(match (k, a) {
            (_, Json::Null) => kind.default_arg(i),
            (k, _) if k.is_entity() => {
                let arr = a.arr();
                let ek = crate::model::EntKind::parse(arr.first().map(|x| x.as_str()).unwrap_or(""))
                    .ok_or_else(|| "bad entity reference".to_string())?;
                // the kind the slot takes and an index the sketch has: a binding's record is
                // untrusted the way a document is, and every reader past this one indexes by
                // the spec's kind — a mismatch or an overrun is a panic there, an abort in wasm
                if !crate::constraints::kind_matches(*k, ek) {
                    return Err(format!("{} slot does not take {}", k.a(), ek.a()));
                }
                let i = arr.get(1).map(|x| x.as_i64()).unwrap_or(0);
                if i < 0 || i as usize >= sk.count(ek) {
                    return Err(format!("{} index {i} out of range", ek.as_str()));
                }
                Arg::Ent(EntRef::new(ek, i as usize))
            }
            // a hidden unknown arrives as its number, or `{"value", "pinned"}` when whoever
            // computed it means it to stay — the same form the document uses
            (crate::constraints::SpecKind::Param, _) => Arg::Seed {
                value: a.get("value").map(|x| x.as_f64()).unwrap_or_else(|| a.as_f64()),
                pinned: a.get("pinned").map(|x| x.as_bool()).unwrap_or(false),
            },
            (crate::constraints::SpecKind::Int, _) => Arg::Int(a.as_i64()),
            (crate::constraints::SpecKind::Bool, _) => Arg::Bool(a.as_bool()),
            (crate::constraints::SpecKind::Str, _) => Arg::Str(a.as_str().to_string()),
            // a dimension may arrive as text, under `set_dimension`'s rule: a bare number is a
            // constant in the units a person writes (degrees for an angle), anything else an
            // expression — `"w = 1"` — evaluated once it is added
            (k, Json::Str(text)) if k.is_dimension() => match crate::expr::literal(text) {
                Some(v) => Arg::Num(crate::expr::to_arg_units(*k, v)),
                None => {
                    crate::expr::parse(text)?;
                    Arg::Expr(crate::expr::Expr::new(text.trim(), 0.0))
                }
            },
            _ => Arg::Num(a.as_f64()),
        });
    }
    // a hidden unknown nobody supplied starts where the geometry puts it
    let said = |i: usize| !crate::io::omitted(raw.get(i));
    crate::constraints::seed_omitted(sk, kind, &mut args, |i| !said(i))?;
    // what it means where its operands are drawn — the relation in space across planes — read
    // as a statement is (`program::as_drawn`)
    let (kind, args) = crate::program::as_drawn(sk, kind, args, said)?;
    // the tangencies read their branch off the sketch when none was supplied
    let omitted = !said(2);
    if omitted && kind == CKind::TangentLineCircle {
        return Ok(Constraint::tangent_line_circle(sk, args[0].ent(), args[1].ent(), None));
    }
    if omitted && kind == CKind::TangentCircleCircle {
        return Ok(Constraint::tangent_circle_circle(sk, args[0].ent(), args[1].ent(), None));
    }
    let mut c = Constraint::new(kind, args);
    if omitted && kind == CKind::TangentLineCircle3 {
        c = c.on_drawn_side(sk);
    }
    c.soft = v.get("soft").map(|x| x.as_bool()).unwrap_or(false) || kind.soft_by_default();
    // as in `io::from_json`: a claim that would own an unknown is not one this kind can carry
    c.claim = v.get("claim").map(|x| x.as_bool()).unwrap_or(false) && kind.claimable();
    c.witness = v.get("witness").filter(|_| c.claim)
        .map(|x| x.as_i64()).and_then(|w| u32::try_from(w).ok());
    Ok(c)
}

/// How many intervals a meshing is traced over for a report (#283).
pub const MESHING_STEPS: usize = 24;

/// What meshing `i` comes to after the solve (#283), in a line: whether its flanks touch at a
/// point or along a line, the transmission error's range over its phase, and how long the path of
/// contact is — or why it could not be traced.
pub fn meshing_text(sk: &Sketch, i: usize) -> String {
    let name = &sk.meshings[i].name;
    let t = match meshing_trace(sk, i) {
        Ok(t) => t,
        Err(why) => return format!("{name}: not traced — {why}"),
    };
    let Some([lo, hi]) = t.error_range() else {
        return format!("{name}: not traced — no contact where its point holds it");
    };
    let n = t.found().count();
    let lines = t.found().filter(|s| s.line).count();
    let contact = match lines {
        0 => "point contact",
        l if l == n => "line contact",
        _ => "point and line contact",
    };
    let deg = |v: f64| format!("{}°", crate::expr::reading(SpecKind::Scalar, v));
    let ratio = t.found().any(|s| s.gear_error.is_some());
    let what = if ratio { "the gear's angle" } else { "the gear's lag" };
    let (first, last) = (t.phases[0], *t.phases.last().expect("a trace has a phase"));
    let path = crate::expr::reading(SpecKind::Length, t.path_length());
    let mut text = format!("{name}: {contact}; transmission error ({what}) {} … {} over the phase \
                            {} … {}, the path of contact {path} long", deg(lo), deg(hi), deg(first),
                           deg(last));
    if n < t.phases.len() {
        text += &format!(" ({} of {} phases found)", n, t.phases.len());
    }
    text
}

/// What the drawing says of each body traced in space (#326): a curve or a surface, and whether
/// it is **regular** over its domain — its derivatives in its formals independent at every place
/// of a grid across it (`traced::regularity`), else where it is least so: the undercut check of a
/// flank seen from its member.
pub fn traced_text(sk: &Sketch, i: usize) -> String {
    let t = &sk.traced[i];
    let domain = t.domain();
    // a body that states a rate is integrated from its home, and says how far (#339 D2)
    if let Some(reach) = crate::traced::rate_reach(sk, i) {
        let said = reach_text(reach, t.home[0], (domain[0][0], domain[0][1]));
        return format!("{}: a curve traced in space, {said}", t.name);
    }
    // over two formals, marched along the first by the method of lines (#339 D4)
    if let Some(reach) = crate::traced::lines_reach(sk, i) {
        let on = crate::traced::lines_pieces(sk, i).unwrap_or(Ok(crate::lines::PIECES));
        return format!("{}: a surface traced in space, {}", t.name,
                       lines_text(on, reach, t.home[0], (domain[0][0], domain[0][1])));
    }
    let what = if t.formals() == 2 { "a surface" } else { "a curve" };
    let k = crate::traced::consts_of(sk, t);
    let theta = crate::traced::theta(sk, t);
    let n = 12;
    let grid = |d: [f64; 2], j: usize, n: usize| d[0] + (d[1] - d[0]) * j as f64 / n as f64;
    let mut least: Option<(f64, [f64; 2])> = None;
    let mut missed = 0;
    for a in 0..=n {
        for b in 0..=if t.formals() == 2 { n } else { 0 } {
            let place = [grid(domain[0], a, n), grid(domain[1], b, n)];
            match crate::traced::regularity(&k, &theta, place) {
                Some(r) if least.is_none_or(|(l, _)| r < l) => least = Some((r, place)),
                Some(_) => {}
                None => missed += 1,
            }
        }
    }
    let name = &t.name;
    let deg = |v: f64| crate::expr::reading(SpecKind::Scalar, v);
    let mut text = match least {
        None => format!("{name}: {what} traced in space, not read anywhere over its domain"),
        Some((r, _)) if r > 1e-6 => format!("{name}: {what} traced in space, regular over its domain"),
        Some((_, [u, s])) if t.formals() == 2 => {
            format!("{name}: {what} traced in space, folding near ({}, {})", deg(u), deg(s))
        }
        Some((_, [u, _])) => format!("{name}: {what} traced in space, stopping near {}", deg(u)),
    };
    if missed > 0 && least.is_some() {
        text += &format!(" ({missed} places not solved)");
    }
    text
}

/// What the drawing says of a curve whose body states a rate (#339 D2): integrated from its home
/// across its interval, or refused where its rates lose rank — the place, as a station that
/// loses rank is said today — or where the march ran past its bound of steps.  `None` for any
/// other curve.
pub fn rates_text(sk: &Sketch, i: usize) -> Option<String> {
    let cv = sk.curves.get(i)?;
    let crate::model::CurveBody::Trace(l) = &sk.curve_defs[cv.def as usize].body else {
        return None;
    };
    let home = sk.curve_home(i);
    let reach = crate::locus::rate_reach(&l.flat, &sk.curve_vars(i, home), home, cv.over.pair())?;
    Some(reach_text(reach, home, cv.over.pair()))
}

/// How far a surface's march reached each way from `home` across `domain` (#339 D4), in the CLI's
/// words, and on how many pieces of its second formal (#379) — or that so many do not hold it, and
/// it is refused: where it is refused, why — its rates lost rank at a node, or the surface folds
/// there — and at which node along the sampled formal.
fn lines_text(on: Result<usize, usize>, reach: [crate::lines::Reached; 2], home: f64,
              domain: (f64, f64)) -> String {
    use crate::lines::Why;
    let num = |v: f64| crate::expr::reading(SpecKind::Scalar, v);
    let pieces = match on {
        Ok(n) => n,
        Err(n) => return format!("refused: {n} pieces of its second formal, the most it is \
            marched on, do not hold it to the march on {}", 2 * n),
    };
    let mut out = format!("marched on {pieces} pieces from its home at {}", num(home));
    for r in reach {
        match r {
            Ok(()) => {}
            Err(None) => return format!("not marched: its home at {} is not to be had, or is \
                not regular", num(home)),
            Err(Some((refusal, why))) => {
                let at = num(refusal.at());
                out += &match why {
                    Why::Fold { sigma } => format!(", refused at {at}: it folds there, near {} \
                        along its second formal", num(sigma)),
                    Why::Rank { sigma } if sigma.is_finite() => format!(", refused at {at}: its \
                        rates lose rank there, near {} along its second formal", num(sigma)),
                    Why::Rank { .. } => format!(", refused at {at}: its rates lose rank there"),
                    Why::Steps => format!(", refused at {at}: the march ran past its bound of \
                        steps (stiff, or near where it folds)"),
                };
            }
        }
    }
    let (a, b) = domain;
    if !out.contains("refused") {
        out += &format!(" across ({}, {})", num(a), num(b));
    }
    out
}

/// How far a march reached each way from `home` across `domain`, in the CLI's words.
fn reach_text(reach: [crate::rates::Reached; 2], home: f64, domain: (f64, f64)) -> String {
    let num = |v: f64| crate::expr::reading(SpecKind::Scalar, v);
    let mut out = format!("integrated from its home at {}", num(home));
    for r in reach {
        match r {
            Ok(()) => {}
            Err(None) => return format!("not integrated: its home at {} is not to be had",
                num(home)),
            Err(Some(crate::ode::Refusal::Undefined { at })) => {
                out += &format!(", refused at {}: its rates lose rank there", num(at))
            }
            Err(Some(crate::ode::Refusal::Steps { at })) => {
                out += &format!(", refused at {}: the march ran past its bound of steps (stiff, \
                    or near where its rates lose rank)", num(at))
            }
        }
    }
    let (a, b) = domain;
    if !out.contains("refused") {
        out += &format!(" across ({}, {})", num(a), num(b));
    }
    out
}

/// Meshing `i` traced over its phase for a report, from the first point held to it.
fn meshing_trace(sk: &Sketch, i: usize) -> Result<crate::envelope::meshing::Trace, String> {
    crate::envelope::meshing::Meshing::named(sk, i).and_then(|m| m.traced(MESHING_STEPS))
}

/// Every meshing's trace (#283): by name, each phase in degrees with the lag, the gear's angle
/// error, the contact in the fixed frame, and whether it is a line contact — or why it could not
/// be traced.
pub fn meshings_json(sk: &Sketch) -> Json {
    let one = |i: usize| -> Json {
        let name = Json::Str(sk.meshings[i].name.clone());
        match meshing_trace(sk, i) {
            Err(why) => object([("name", name), ("error", Json::Str(why))]),
            Ok(t) => {
                let rows = t.phases.iter().zip(&t.samples).map(|(&phase, s)| match s {
                    None => object([("phase", Json::Num(phase))]),
                    Some(s) => object([
                        ("phase", Json::Num(phase)),
                        ("lag", Json::Num(s.place.lag)),
                        ("gear_error", s.gear_error.map_or(Json::Null, Json::Num)),
                        ("position", floats(&s.position)),
                        ("line", Json::Bool(s.line)),
                    ]),
                }).collect();
                object([("name", name), ("trace", Json::Arr(rows))])
            }
        }
    };
    Json::Arr((0..sk.meshings.len()).map(one).collect())
}

/// **The claims about solids, and the curves stated on a face, a report was asked to leave
/// unjudged** (`solventc --no-check`, `--no-diagnose`): how many of each there are, a line for each
/// kind there is, said where their verdicts would be, so a run that judged none is never read as
/// one where every one held.  True whatever else the run builds (#1852): a solid built for an
/// output or by `--build` judges no claim, and an output that writes a curve stated on a face
/// judges it for itself (`solid::on_face::marks`).
pub fn solid_claims_unjudged_texts(sk: &Sketch) -> Vec<String> {
    let stated = sk.on_faces.iter().filter(|m| !m.claim).count();
    let claims = sk.solid_claims.len() + sk.clear_among.len() + sk.on_faces.len()
        + sk.face_touches.len() - stated;
    let mut said = Vec::new();
    if let Some((s, them, holds)) = one_or_many(claims) {
        said.push(format!("{claims} claim{s} about solids not judged: no solid was built to judge \
                           {them}, so whether {holds} is not said"));
    }
    if stated > 0 {
        let (s, leaves) = if stated == 1 { ("", "it leaves the face") }
            else { ("s", "one leaves its face") };
        said.push(format!("{stated} curve{s} stated on a face not judged: if {leaves}, only an \
                           output that would carry it says so"));
    }
    said
}

/// **The claims over a set of faces a run left unjudged** (#1867), `n` of them: those
/// `solventc --no-check` would have built a solid for (`program::faces_read`), or any where a run
/// told to leave claims reached no pose to judge them at.  Said as those about solids are, and true
/// as theirs is whatever else the run builds; `None` where none was left.
pub fn face_claims_unjudged_text(n: usize) -> Option<String> {
    let (s, them, holds) = one_or_many(n)?;
    Some(format!("{n} claim{s} over a set of faces not judged: no solid was built to judge {them}, \
                  so whether {holds} is not said"))
}

/// **The claims over the geometry a run with no diagnosis left** (`solventc --no-diagnose`, #1867),
/// `n` of them (`geometry_claims`); `None` where there is none.
pub fn geometry_claims_unjudged_text(n: usize) -> Option<String> {
    let (s, _, holds) = one_or_many(n)?;
    Some(format!("{n} claim{s} over the geometry not judged: no diagnosis was made, so whether \
                  {holds} is not said"))
}

/// How `n` claims are spoken of, their plural, `them` and `they hold`; `None` of none.
fn one_or_many(n: usize) -> Option<(&'static str, &'static str, &'static str)> {
    match n {
        0 => None,
        1 => Some(("", "it", "it holds")),
        _ => Some(("s", "them", "they hold")),
    }
}

/// How many claims the document makes over its geometry, which the diagnosis judges
/// (`diagnose::claims`): each statement once in each instance and copy, however many rows its word
/// is, and a `claim { … }` block once.
pub fn geometry_claims(sk: &Sketch, map: &crate::program::SourceMap) -> usize {
    let (mut blocks, mut stated) = (BTreeSet::new(), BTreeSet::new());
    let mut unplaced = 0;
    for c in sk.constraints.iter().filter(|c| c.claim) {
        match (c.witness, map.site_of_constraint(c.id)) {
            (Some(w), _) => { blocks.insert(w); }
            (None, Some(site)) => { stated.insert((site.stmt, &site.path)); }
            (None, None) => unplaced += 1,
        }
    }
    blocks.len() + stated.len() + unplaced
}

/// **A solid drawn, not built** (#762): what an output read from solid `i`'s evaluation (a
/// picture, a glTF, a faceted STL) says where that evaluation is its field's or its facet term's
/// rather than its exact build (`EvaluatedSolid::unbuilt`) — what it was drawn from and the
/// refusal that left it so, as an export of it would refuse.  So a quick look at a solid whose
/// build fails says that it fails, at the edit that made it so.
pub fn unbuilt_text(sk: &crate::model::Sketch, i: usize, u: &crate::solid::Unbuilt) -> String {
    let from = match u.from {
        crate::solid::DrawnFrom::Field => "its material field",
        crate::solid::DrawnFrom::Facets => "its facet term",
    };
    crate::vocab::public_words(&format!("`{}` is drawn from {from}, {u}", sk.solid_name(i)))
}

/// **A solid drawn without a round that is refused** (#961): what a picture of solid `i` says where
/// it is drawn as the part without its refused rounds (`solid::without::refused`), with why — one
/// that cannot exist told from one not built yet, whose field would be no more than a look at it.
pub fn without_text(sk: &crate::model::Sketch, i: usize, u: &crate::solid::Unbuilt) -> String {
    let what = if u.impossible { "a round or a chamfer that cannot exist" } else { "a round or a chamfer" };
    crate::vocab::public_words(&format!("`{}` is drawn without {what}, {u}", sk.solid_name(i)))
}

/// **A solid measured off a mesh, said** (`--where`): one with no exact build (`unbuilt_text`) has
/// its volume and its areas read off the facets it is drawn by, where every other's are its exact
/// build's, and, where the field the mesh is of is searched with no proof that every pass of a tool
/// is met (`solid::unproven_sweep`), that; `None` for one of those, and for one not evaluated.
pub fn off_a_mesh_text(sk: &Sketch, i: usize) -> Option<String> {
    let solid = sk.built_solid(i, crate::solid::ApproximationPolicy::Report)?.ok()?;
    solid.unbuilt()?;
    Some(crate::vocab::public_words(&format!(
        "the volume and the areas of `{}` are read off a mesh of it, near and not exact{}",
        sk.solid_name(i), match crate::solid::unproven_sweep(sk, i) {
            Some(s) => format!("; and a pass of the tool of `{}` too brief for the search of its roll \
                                to meet is not ruled out", sk.solid_name(s)),
            None => String::new(),
        })))
}

/// **What writes a solid whose exact export was refused** (#904 A15): where solid `i`'s boundary
/// is its material field's (`Sketch::is_swept`: a continuous sweep no ball's tube builds, or a
/// region only the field builds), the faceted output a host offers — `way`, the host's own name
/// for it — writes that reading, said beside the refusal so it is not the end of the road.  An
/// exact export never writes the field in its place: its file is the build held to the export's
/// tolerance, and a mesh of the field is neither, which the faceted file says against itself
/// (`unbuilt_text`).  `None` for a solid with no field to write.
pub fn field_read_instead(sk: &crate::model::Sketch, i: usize, way: &str) -> Option<String> {
    sk.is_swept(i).then(|| format!(
        "`{}` is read by its material field, and {way} writes that reading instead: drawn from \
         the field, not built, and not held to the export's tolerance", sk.solid_name(i)))
}

/// What a claim about solids came to, in a word or two.
fn outcome_text(outcome: crate::diagnose::SolidOutcome) -> &'static str {
    use crate::diagnose::SolidOutcome;
    match outcome {
        SolidOutcome::SampledSuccess => "sampled success (continuous interval unproven)",
        SolidOutcome::Holds => "holds",
        SolidOutcome::Refuted => "refuted",
        SolidOutcome::Indeterminate => "undecided",
    }
}

/// **A claim that no two of several solids share material** (#1894), a line each: what it came to and
/// how much was read, then what a check of every pair lists (`interference_text`) — each pair that
/// shares material, how deep and between which faces, and what could not be judged.  The first says
/// so where the drawing has numbers with limits (`as_drawn`).
pub fn clear_among_texts(sk: &Sketch, v: &crate::diagnose::AmongVerdict) -> Vec<String> {
    use crate::clear::Checked;
    let nowhere = |_: usize| None;
    let head = format!("{} — {}", v.text(), outcome_text(v.outcome()));
    let (read, rows) = match v.found() {
        Err(why) => return vec![as_drawn(sk, &format!("{head}: {why}"))],
        Ok(Checked::Here(f)) => (interference_counts(f), interference_rows(sk, f, &nowhere)),
        Ok(Checked::Over(f)) => (format!("sampled at {}, {}", f.samples,
            interference_over_counts(f)), interference_over_rows(sk, f, &nowhere)),
    };
    let mut lines = vec![as_drawn(sk, &format!("{head}, {read}"))];
    lines.extend(rows.into_iter().map(Row::text));
    lines
}

/// The same as data, in the shape of a claim about two solids (`solid_claim_json`): what was
/// measured is the deepest overlap, as a room below none; and all of it (`interference`).
pub fn clear_among_json(sk: &Sketch, v: &crate::diagnose::AmongVerdict) -> Json {
    use crate::clear::Checked;
    let deepest = v.witness();
    let mut o = object([
        ("statement", v.text().into()),
        ("text", clear_among_texts(sk, v).join("\n").into()),
        ("measured", deepest.map_or(Json::Null, |m| Json::Num(-m.depth))),
        ("tolerance", deepest.map_or(Json::Null, |m| Json::Num(m.within))),
        ("nearest", deepest.and_then(|m| m.nearest.as_ref()).map_or(Json::Null, nearest_json)),
        ("verdict", v.outcome().as_str().into()),
        ("method", match v.sampled() { true => "sampling", false => "single-pose" }.into()),
        ("continuousProof", false.into()),
        ("reason", v.found().err().map_or(Json::Null, Json::from)),
        ("interference", match v.found() {
            Ok(Checked::Here(f)) => interference_json(sk, f),
            Ok(Checked::Over(f)) => interference_over_json(sk, f),
            Err(_) => Json::Null,
        }),
    ]);
    if toleranced(sk) { o.set("asDrawnOnly", true.into()); }
    o
}

/// The same immutable claim result supplies terminal and JSON reports.
pub fn solid_claim_text(v: &crate::diagnose::SolidVerdict) -> String {
    let outcome = outcome_text(v.outcome());
    let mut text = format!("{} — {outcome}", v.text());
    // how much nearer than was measured the two may come, where it is proved (#61)
    if let Some(Ok(by)) = v.certified() {
        text += &format!(", certified to {}{}", crate::diagnose::proved_length_text(by), v.unit());
    }
    // a claim at the drawing's pose that could not be measured says why, which names the solid
    // (#615); poses that did not solve are a sweep's
    let failed_here = match v.poses() {
        [p] if v.sweep().is_none() => p.evaluation().err(),
        _ => None,
    };
    if let Some(reason) = failed_here {
        text += &format!(": {reason}");
    } else if v.valid_samples().next().is_none() {
        text += ": no solved valid poses";
    }
    if let Some(i) = v
        .measurement()
        .and_then(crate::clear::Measurement::interval)
    {
        let (lower, upper) = (crate::syntax::num(i.lower()), crate::syntax::num(i.upper()));
        // an overlap whose depth the facets know only to an interval has no figure of its own (#1967)
        let loose = v.representative().and_then(|p| p.evaluation().ok())
            .is_some_and(crate::clear::GeometricEvidence::loosely_deep);
        text += &match v.measured().filter(|_| !loose) {
            Some(d) => {
                format!(", measured {} (interval [{lower}, {upper}])", crate::syntax::num(d))
            }
            None => format!(", measured only to the interval [{lower}, {upper}]"),
        };
    }
    // two told apart by their boxes were not measured, and what is known is said as that (#1888)
    if let Some(d) = v.measurement().and_then(crate::clear::Measurement::at_least) {
        text += &format!(", at least {} apart by their boxes", crate::syntax::num(d));
    }
    if let Some(Err(why)) = v.certified() {
        text += &format!(", not certified: {why}");
    }
    if let Some(sw) = v.sweep() {
        let unit = if sw.dimension() == crate::units::Dim::ANGLE {
            "deg"
        } else {
            ""
        };
        text += &format!(
            ", sampling {} poses ({} failed), {} in [{}{}, {}{}]{}, {} valid",
            v.samples(),
            v.failures().count(),
            sw.name(),
            crate::syntax::num(sw.from()),
            unit,
            crate::syntax::num(sw.to()),
            unit,
            crate::follow::held_text(v.held()),
            v.valid_samples().count()
        );
        if let Some(p) = v.worst() {
            text += &format!(
                ", {} at {}{}",
                if v.counterexample().is_some() {
                    "counterexample"
                } else {
                    "worst"
                },
                crate::syntax::num(p),
                unit
            );
        }
    }
    // a claim refuted or undecided says where to look: the face of each solid, and where in the
    // world they meet deepest or come nearest
    if let (Some(n), false) = (v.nearest(), v.holds() == Some(true)) {
        text += &format!("\n    {}", nearest_text(n));
    }
    // Every unresolved pose is disclosed, including failed solves and uncertain geometry; a lone
    // claim's failure is said once, above.
    for p in v.poses().iter().filter(|p| failed_here.is_none() && p.holds().is_none()) {
        let reason = match p.evaluation() {
            Err(reason) => reason.to_string(),
            Ok(e) => {
                let reason = match e.predicate() {
                    crate::clear::Predicate::Unresolved(reason) => reason.as_str(),
                    _ => "requested spacing is within geometric uncertainty",
                };
                // and what reading it again finer came to (#904 A17)
                match e.finer() {
                    Some(Ok(to)) => format!("{reason}, read finer near the closest approach to \
                        within {} of the surfaces", crate::syntax::num(to)),
                    Some(Err(why)) => format!("{reason}, and not read finer: {why}"),
                    None => reason.to_string(),
                }
            }
        };
        let at = p
            .parameter()
            .map(|t| format!(" at {}", crate::syntax::num(t)))
            .unwrap_or_default();
        text += &format!("\n    unresolved{at}: {reason}");
    }
    text
}

/// **What a curve said to lie on a face came to** (#1394), in one line: a claim answered as every
/// claim is, and a statement said where the drawing breaks it — where the curve leaves the face,
/// over which edge, and how far off it comes.
pub fn on_face_text(units: crate::units::Units, v: &crate::diagnose::FaceVerdict) -> String {
    let length = |x: f64| format!("{} {}",
        crate::expr::reading(crate::constraints::SpecKind::Length, x), units.name());
    let why = match &v.off {
        Err(why) => return format!("{} — undecided: {}", v.text, crate::vocab::public_words(why)),
        Ok(None) => return format!("{} — holds", v.text),
        Ok(Some(off)) => match (off.in_surface, off.partly) {
            (false, _) => format!("it is off the face's surface by {} at {}", length(off.by),
                                  point_text(off.at)),
            (true, false) => format!("no part of it read is on the face: it is {} past its edge \
                                      at {}", length(off.by), point_text(off.at)),
            (true, true) => format!("it leaves the face at {}{}, and comes {} off it",
                point_text(off.at),
                off.over.as_ref().map_or(String::new(), |f| format!(", over its edge with {f}")),
                length(off.by)),
        },
    };
    format!("{} — {}: {why}", v.text, if v.on.claim { "refuted" } else { "broken" })
}

/// `on_face_text`'s, as the JSON reports carry it: a claim's verdict in `solid_claim_json`'s
/// words, with the place it is off the face.
pub fn on_face_json(units: crate::units::Units, v: &crate::diagnose::FaceVerdict) -> Json {
    let off = v.off.as_ref().ok().and_then(Option::as_ref);
    object([
        ("stmt", Json::Int(v.on.stmt as i64)),
        ("statement", v.text.as_str().into()),
        ("line", on_face_text(units, v).into()),
        ("claim", v.on.claim.into()),
        ("verdict", match v.holds() {
            Some(true) => "holds",
            Some(false) => "refuted",
            None => "undecided",
        }.into()),
        ("measured", off.map_or(Json::Null, |o| Json::Num(o.by))),
        ("tolerance", Json::Null),
        ("nearest", Json::Null),
        ("at", off.map_or(Json::Null, |o| Json::Arr(o.at.map(Json::Num).to_vec()))),
        ("over", off.and_then(|o| o.over.clone()).map_or(Json::Null, Json::Str)),
    ])
}

/// **What two faces claimed to touch came to** (#1895), in one line: the area they touch over and
/// how closely that is known, or how they stand instead, how far apart and where.
pub fn touch_text(units: crate::units::Units, v: &crate::diagnose::TouchVerdict) -> String {
    use crate::solid::touching::{How, Touch};
    let length = |x: f64| format!("{} {}",
        crate::expr::reading(crate::constraints::SpecKind::Length, x), units.name());
    let area = |x: f64, figures| {
        let length = crate::units::Dim::LENGTH;
        length.mul(length).reading(x, units, figures)
    };
    let (how, gap, at) = match &v.read {
        Err(why) => return format!("{} — undecided: {}", v.text, crate::vocab::public_words(why)),
        Ok(Touch::Over { area: a, within, whole }) => return format!(
            "{} — holds: over {}{}, to within {}", v.text, if *whole { "" } else { "at least " },
            area(*a, 6), area(*within, 2)),
        Ok(Touch::Off { how, gap, at }) => (how, *gap, at.map(point_text)),
    };
    let [a, b] = &v.faces;
    let [p, q] = &at;
    let nearest = || format!("{} apart, nearest between {a} at {p} and {b} at {q}", length(gap));
    let why = match how {
        How::Apart => format!("they stand {}", nearest()),
        How::Sunk => format!("they are sunk {} past each other, from {a} at {p} to {b} at {q}",
                             length(gap)),
        How::Beside => format!("they lie on one surface side by side, {}", nearest()),
        How::Edge => format!("they lie on one surface and share an edge and no area, at {p}"),
        How::Point => format!("they lie on one surface and meet at a point and share no area, at \
                               {p}"),
        How::SameWay => format!("they lie on one surface and face the same way, at {p}: the two \
                                 solids are to one side of it"),
        // (as near square on as two surfaces' normals are read)
        How::Meets(lean) if lean.to_degrees() < 1e-3 => format!("they meet at {p} and lie on two \
            surfaces, tangent there"),
        How::Meets(lean) => format!("they meet at {p} and lie on two surfaces, {}° between them \
            there", crate::json::fmt_g(lean.to_degrees(), 3)),
    };
    format!("{} — refuted: {why}", v.text)
}

/// `touch_text`'s, as the JSON reports carry it: a claim's verdict in `solid_claim_json`'s words,
/// `measured` how far apart the two stand and `at` where, a point of each; the `area` they touch
/// over and how closely it is known (`within`), at least that where not `whole`.
pub fn touch_json(units: crate::units::Units, v: &crate::diagnose::TouchVerdict) -> Json {
    use crate::solid::touching::Touch;
    let (over, off) = match &v.read {
        Ok(Touch::Over { area, within, whole }) => (Some((*area, *within, *whole)), None),
        Ok(Touch::Off { gap, at, .. }) => (None, Some((*gap, *at))),
        Err(_) => (None, None),
    };
    let point = |p: [f64; 3]| Json::Arr(p.map(Json::Num).to_vec());
    object([
        ("stmt", Json::Int(v.on.stmt as i64)),
        ("statement", v.text.as_str().into()),
        ("line", touch_text(units, v).into()),
        ("claim", true.into()),
        ("verdict", match v.holds() {
            Some(true) => "holds",
            Some(false) => "refuted",
            None => "undecided",
        }.into()),
        ("measured", off.map_or(Json::Null, |o| Json::Num(o.0))),
        ("tolerance", Json::Null),
        ("nearest", Json::Null),
        ("at", off.map_or(Json::Null, |o| Json::Arr(o.1.map(point).to_vec()))),
        ("area", over.map_or(Json::Null, |o| Json::Num(o.0))),
        ("within", over.map_or(Json::Null, |o| Json::Num(o.1))),
        ("whole", over.map_or(Json::Null, |o| o.2.into())),
    ])
}

/// A point of the world as a report says it: `(12.7, -3.2, 18)` — a number that is rounding
/// beside the others, `(20, -4.9e-15, 0)`, said as the 0 it is.
fn point_text(x: [f64; 3]) -> String {
    let least = 1e-13 * x.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
    let n = |v: f64| {
        let v = if v.abs() <= least { 0.0 } else { v };
        crate::expr::reading(crate::constraints::SpecKind::Length, v)
    };
    format!("({}, {}, {})", n(x[0]), n(x[1]), n(x[2]))
}

/// Where a claim about two solids was measured, in words: `deepest at (…), between a.f and b.g`
/// where their material is common, `nearest at (…), between a.f and b.g` where their boundaries
/// touch or cross, and `nearest between a.f at (…) and b.g at (…)` where they come no nearer.
fn nearest_text(n: &crate::clear::Nearest) -> String {
    let (at_a, at_b) = (point_text(n.at_a), point_text(n.at_b));
    // a given body's face said as one of its faces, which is all a reader can write of it
    let said = |f: &str| crate::vocab::face_said(f);
    let n = crate::clear::Nearest { a: said(&n.a), b: said(&n.b), ..n.clone() };
    if n.deepest || n.at_a == n.at_b {
        let word = if n.deepest { "deepest" } else { "nearest" };
        format!("{word} at {at_a}, between {} and {}", n.a, n.b)
    } else {
        format!("nearest between {} at {at_a} and {} at {at_b}", n.a, n.b)
    }
}

/// Where a solid is written, where the reader has a place to say (`engine.sv:46:1`).
type Site<'a> = &'a dyn Fn(usize) -> Option<String>;

/// Solid `i`, at its statement where the reader has a place to say.
fn solid_at(sk: &crate::model::Sketch, i: usize, site: Site) -> String {
    match site(i) {
        Some(at) => format!("`{}` ({at})", sk.solid_name(i)),
        None => format!("`{}`", sk.solid_name(i)),
    }
}

/// **What building every solid came to** (`brep::export::all_built`, #1056), a line each: how many
/// were built and what it came to, then each that holds no material with the statement that emptied
/// it, and each that did not build with why.
pub fn all_built_text(sk: &crate::model::Sketch, found: &crate::brep::export::AllBuilt, site: Site)
    -> Vec<String> {
    let unbuilt = found.refused.len() + found.drawn.len();
    let mut head = format!("build: {}", counted(found.solids.len(), "solid"));
    head += &match found.empty.len() {
        0 if unbuilt == 0 => ": each holds material".to_string(),
        0 => String::new(),
        n => format!(": {n} empty"),
    };
    if unbuilt > 0 {
        head += &format!("{} {unbuilt} not built", if found.empty.is_empty() { ":" } else { "," });
    }
    let mut lines = vec![head];
    for (i, why) in &found.empty {
        lines.push(format!("  {} is empty: {why}", solid_at(sk, *i, site)));
    }
    for (i, why) in &found.refused {
        lines.push(format!("  {} is not built: {why}", solid_at(sk, *i, site)));
    }
    for (i, u) in &found.drawn {
        lines.push(format!("  {}", unbuilt_text(sk, *i, u)));
    }
    lines
}

/// **That a run built none of the document's solids** (#1056), where it has any: what it reports as
/// solved may hold one its own statements leave no material, so it says that it did not look, and
/// what does.  Nothing where one was built, whatever for, as the drawing now stands, or where a
/// claim about solids was `judged`, which builds them, over a parameter in copies of the drawing.
pub fn none_built_text(sk: &crate::model::Sketch, judged: bool) -> Option<String> {
    use crate::solid::ApproximationPolicy::{Mesh, Report};
    let _holding = sk.caches.held.open();
    let objects = crate::model::objects(sk);
    let built = |&i: &usize| sk.supplied_exact_solid(i).is_some()
        || [Mesh, Report].into_iter().any(|p| sk.built_solid(i, p).is_some());
    (!judged && !objects.is_empty() && !objects.iter().any(built)).then(|| {
        "no solid was built: --build checks that each one builds and holds material".to_string()
    })
}

/// `all_built_text`'s findings as data.
pub fn all_built_json(sk: &crate::model::Sketch, found: &crate::brep::export::AllBuilt) -> Json {
    let named = |i: usize, why: String| object([
        ("solid", sk.solid_name(i).as_str().into()),
        ("reason", why.as_str().into()),
    ]);
    let refused = found.refused.iter().map(|(i, why)| named(*i, why.clone()));
    let drawn = found.drawn.iter().map(|(i, u)| named(*i, unbuilt_text(sk, *i, u)));
    object([
        ("solids", Json::Int(found.solids.len() as i64)),
        ("empty", Json::Arr(found.empty.iter().map(|(i, why)| named(*i, why.clone())).collect())),
        ("unbuilt", Json::Arr(refused.chain(drawn).collect())),
    ])
}

/// The two solids of a pair, each at its statement.
fn meeting_pair(sk: &crate::model::Sketch, m: &crate::clear::Meeting, site: Site) -> String {
    format!("{} and {}", solid_at(sk, m.a, site), solid_at(sk, m.b, site))
}

/// How deep a pair overlaps, to what it may be off.
fn meeting_depth(sk: &crate::model::Sketch, m: &crate::clear::Meeting) -> String {
    let length = |x: f64| format!("{}{}",
        crate::expr::reading(crate::constraints::SpecKind::Length, x), sk.units.name());
    let within = if m.within > 0.0 { format!(" (within {})", length(m.within)) } else { String::new() };
    format!("overlap {} deep{within}", length(m.depth))
}

/// That the pair's own claim may allow what it shares, where that is not decided.
fn meeting_open(m: &crate::clear::Meeting) -> String {
    m.open.as_ref().map_or(String::new(), |why|
        format!(", and whether its own claim allows that is undecided: {why}"))
}

/// Where a pair meets, on a line of its own.
fn meeting_place(m: &crate::clear::Meeting) -> String {
    m.nearest.as_ref().map_or(String::new(), |n| format!("\n    {}", nearest_text(n)))
}

fn counted(n: usize, what: &str) -> String {
    format!("{n} {what}{}", if n == 1 { "" } else { "s" })
}

fn interference_counts(f: &crate::clear::Interference) -> String {
    interference_head(f.solids.len(), f.pairs(), f.near, f.overlapping.len(), f.undecided.len(),
                      f.claimed, f.unbuilt.len())
}

fn interference_over_counts(f: &crate::clear::Swept) -> String {
    interference_head(f.solids.len(), f.pairs(), f.near, f.overlapping.len(), f.undecided.len(),
                      f.claimed, 0)
}

/// How much a check of every pair read and what it came to.
fn interference_head(solids: usize, pairs: usize, near: usize, overlapping: usize,
                     undecided: usize, claimed: usize, unbuilt: usize) -> String {
    let mut head = format!("{}, {} ({near} near)", counted(solids, "solid"), counted(pairs, "pair"));
    head += &match (overlapping, undecided) {
        (0, 0) if claimed > 0 => format!(": {claimed} sharing material, as claimed"),
        (0, 0) => ": none shares material".to_string(),
        (n, 0) => format!(": {n} sharing material"),
        (n, u) => format!(": {n} sharing material, {u} undecided"),
    };
    if claimed > 0 && overlapping + undecided > 0 {
        head += &format!(", {claimed} as claimed");
    }
    if unbuilt > 0 {
        head += &format!(", {} not checked", counted(unbuilt, "solid"));
    }
    head
}

/// **What a check of every pair of solids found** (`clear::interference`, #539), a line each: how
/// much was checked and what it came to, then each pair that shares material, deepest first, each
/// neither reading decides, and each solid left unchecked, with why.
pub fn interference_text(sk: &crate::model::Sketch, found: &crate::clear::Interference, site: Site)
    -> Vec<String> {
    let mut lines = vec![format!("interference: {}", interference_counts(found))];
    lines.extend(interference_rows(sk, found, site).into_iter().map(Row::text));
    lines
}

/// **A pair the sweep has just found to share material** (`clear::interference_over`'s `first`,
/// #1371), said while it still runs: on one line, where the parameter stands at the first sample
/// they do.  How deep they come to be, and at how many samples, is the report's to say.
pub fn interference_first_text(sk: &crate::model::Sketch, over: &crate::model::Running,
                               w: &crate::clear::Worst, site: Site) -> String {
    let held = crate::follow::held_text(&crate::follow::held_beside(sk, &over.name));
    format!("interference over {}{held}: {} {} at {} = {}, the first sample they do", over.name,
        meeting_pair(sk, &w.meeting, site), meeting_depth(sk, &w.meeting), over.name,
        crate::follow::reading(over, w.at, sk.units))
}

/// One finding of a check of every pair: what is said of it, where its two solids meet, the
/// solids it is about, and the parameter's value it is said at.
struct Row<'a> {
    said: String,
    meeting: Option<&'a crate::clear::Meeting>,
    solids: Vec<usize>,
    at: Option<f64>,
    /// `shared`, `undecided`, `unchecked` or `missed`.
    kind: &'static str,
}

impl Row<'_> {
    /// As the report lists it, where the pair meets on a line of its own.
    fn text(self) -> String {
        format!("  {}{}", self.said, self.meeting.map_or(String::new(), meeting_place))
    }
}

fn interference_rows<'a>(sk: &crate::model::Sketch, found: &'a crate::clear::Interference,
                         site: Site) -> Vec<Row<'a>> {
    let pair = |m: &'a crate::clear::Meeting, kind, said: String| Row {
        said: format!("{} {said}{}", meeting_pair(sk, m, site), meeting_open(m)), meeting: Some(m),
        solids: vec![m.a, m.b], at: None, kind,
    };
    let mut rows: Vec<Row> = found.overlapping.iter()
        .map(|m| pair(m, "shared", meeting_depth(sk, m))).collect();
    rows.extend(found.undecided.iter()
        .map(|(m, why)| pair(m, "undecided", format!("may overlap: {why}"))));
    rows.extend(found.unbuilt.iter().map(|(i, why)| Row {
        said: format!("`{}` not checked: {why}", sk.solid_name(*i)), meeting: None,
        solids: vec![*i], at: None, kind: "unchecked",
    }));
    rows
}

/// **What the same check found over a declared parameter** (`clear::interference_over`, #540),
/// saying it is sampled: each pair at its worst sample and how many it is so at, then the solids
/// that do not build and the instants the drawing is not followed to.
pub fn interference_over_text(sk: &crate::model::Sketch, found: &crate::clear::Swept, site: Site)
    -> Vec<String> {
    let over = &found.over;
    let value = |v: f64| crate::follow::reading(over, v, sk.units);
    let held = crate::follow::held_text(&crate::follow::held_beside(sk, &over.name));
    let mut lines = vec![format!("interference over {} in ({}, {}){held}, sampled at {}: {}",
        over.name, value(over.from), value(over.to), found.samples,
        interference_over_counts(found))];
    lines.extend(interference_over_rows(sk, found, site).into_iter().map(Row::text));
    lines
}

fn interference_over_rows<'a>(sk: &crate::model::Sketch, found: &'a crate::clear::Swept,
                              site: Site) -> Vec<Row<'a>> {
    let over = &found.over;
    let at = |v: f64| format!("at {} = {}", over.name, crate::follow::reading(over, v, sk.units));
    let more = |n: usize| match n {
        0 | 1 => String::new(),
        n => format!(" and {} more", counted(n - 1, "sample")),
    };
    let pair = |w: &'a crate::clear::Worst, kind, said: String| Row {
        said: format!("{} {said}{}", meeting_pair(sk, &w.meeting, site), meeting_open(&w.meeting)),
        meeting: Some(&w.meeting),
        solids: vec![w.meeting.a, w.meeting.b], at: Some(w.at), kind,
    };
    let mut rows: Vec<Row> = found.overlapping.iter().map(|w| {
        let of = match w.samples {
            1 => "the one sample they do".to_string(),
            n => format!("the deepest of {n} samples"),
        };
        pair(w, "shared", format!("{} {}, {of}", meeting_depth(sk, &w.meeting), at(w.at)))
    }).collect();
    rows.extend(found.undecided.iter().map(|(w, why)|
        pair(w, "undecided", format!("may overlap {}{}: {why}", at(w.at), more(w.samples)))));
    rows.extend(found.unbuilt.iter().map(|f| Row {
        said: format!("`{}` not checked {}{}: {}", sk.solid_name(f.solid), at(f.at),
            more(f.samples), f.why),
        meeting: None, solids: vec![f.solid], at: Some(f.at), kind: "unchecked",
    }));
    if let Some((t, why)) = found.missed.first() {
        rows.push(Row {
            said: format!("nothing checked {}{}: {why}", at(*t), more(found.missed.len())),
            meeting: None, solids: vec![], at: Some(*t), kind: "missed",
        });
    }
    rows
}

/// **What a check of every pair has found, as a page lists it** (#539, #540): the report's own
/// first line (`head`), then a row a finding in its order — what is said of it, its `kind`
/// (`shared`, `undecided`, `unchecked`, `missed`), the solids it is about by index, the
/// parameter's value it is said at (`at`, null where the drawing stands), and the pair's
/// `depth` and `nearest` as `interference_json` gives them.  `clear` is whether every pair was
/// checked and none shares material but as the drawing claims it may.
pub fn checked_json(sk: &crate::model::Sketch, found: &crate::clear::Checked) -> Json {
    use crate::clear::Checked;
    let nowhere = |_: usize| None;
    let (head, clear, rows) = match found {
        Checked::Here(f) => (interference_text(sk, f, &nowhere).swap_remove(0), f.clear(),
                             interference_rows(sk, f, &nowhere)),
        Checked::Over(f) => (interference_over_text(sk, f, &nowhere).swap_remove(0), f.clear(),
                             interference_over_rows(sk, f, &nowhere)),
    };
    object([
        ("head", head.as_str().into()),
        ("clear", clear.into()),
        ("rows", Json::Arr(rows.into_iter().map(|r| object([
            ("kind", r.kind.into()),
            ("said", r.said.as_str().into()),
            ("solids", Json::Arr(r.solids.iter().map(|&i| Json::Int(i as i64)).collect())),
            ("at", r.at.map_or(Json::Null, Json::Num)),
            ("depth", r.meeting.map_or(Json::Null, |m| Json::Num(m.depth))),
            ("nearest", r.meeting.and_then(|m| m.nearest.as_ref()).map_or(Json::Null, nearest_json)),
        ])).collect())),
    ])
}

fn meeting_json(sk: &crate::model::Sketch, m: &crate::clear::Meeting) -> Json {
    object([
        ("a", sk.solid_name(m.a).as_str().into()),
        ("b", sk.solid_name(m.b).as_str().into()),
        ("depth", Json::Num(m.depth)),
        ("tolerance", Json::Num(m.within)),
        ("volume", m.volume.map_or(Json::Null, Json::Num)),
        ("nearest", m.nearest.as_ref().map_or(Json::Null, nearest_json)),
    ])
}

/// `interference_text`'s findings as data.
pub fn interference_json(sk: &crate::model::Sketch, found: &crate::clear::Interference) -> Json {
    let undecided = |(m, why): &(crate::clear::Meeting, String)| {
        let mut o = meeting_json(sk, m);
        o.set("reason", why.as_str().into());
        o
    };
    object([
        ("solids", Json::Int(found.solids.len() as i64)),
        ("pairs", Json::Int(found.pairs() as i64)),
        ("near", Json::Int(found.near as i64)),
        ("claimed", Json::Int(found.claimed as i64)),
        ("overlapping", Json::Arr(found.overlapping.iter().map(|m| meeting_json(sk, m)).collect())),
        ("undecided", Json::Arr(found.undecided.iter().map(undecided).collect())),
        ("unchecked", Json::Arr(found.unbuilt.iter().map(|(i, why)| object([
            ("solid", sk.solid_name(*i).as_str().into()),
            ("reason", why.as_str().into()),
        ])).collect())),
    ])
}

/// `interference_over_text`'s findings as data: `at` in the units the interval is read in
/// (degrees for an angle), as a claim's `parameter` is.
pub fn interference_over_json(sk: &crate::model::Sketch, found: &crate::clear::Swept) -> Json {
    let worst = |w: &crate::clear::Worst, why: Option<&str>| {
        let mut o = meeting_json(sk, &w.meeting);
        o.set("at", Json::Num(w.at));
        o.set("samples", Json::Int(w.samples as i64));
        if let Some(why) = why {
            o.set("reason", why.into());
        }
        o
    };
    let mut o = object([
        ("over", found.over.name.as_str().into()),
        ("from", Json::Num(found.over.from)),
        ("to", Json::Num(found.over.to)),
        ("samples", Json::Int(found.samples as i64)),
        ("solids", Json::Int(found.solids.len() as i64)),
        ("pairs", Json::Int(found.pairs() as i64)),
        ("near", Json::Int(found.near as i64)),
        ("claimed", Json::Int(found.claimed as i64)),
        ("overlapping", Json::Arr(found.overlapping.iter().map(|w| worst(w, None)).collect())),
        ("undecided", Json::Arr(found.undecided.iter().map(|(w, y)| worst(w, Some(y))).collect())),
        ("unchecked", Json::Arr(found.unbuilt.iter().map(|f| object([
            ("solid", sk.solid_name(f.solid).as_str().into()),
            ("at", Json::Num(f.at)),
            ("samples", Json::Int(f.samples as i64)),
            ("reason", f.why.as_str().into()),
        ])).collect())),
        ("missed", Json::Arr(found.missed.iter().map(|(t, why)| object([
            ("at", Json::Num(*t)),
            ("reason", why.as_str().into()),
        ])).collect())),
    ]);
    set_held(&mut o, &crate::follow::held_beside(sk, &found.over.name));
    o
}

fn nearest_json(n: &crate::clear::Nearest) -> Json {
    object([
        ("a", n.a.as_str().into()),
        ("b", n.b.as_str().into()),
        ("atA", floats(&n.at_a)),
        ("atB", floats(&n.at_b)),
        ("deepest", n.deepest.into()),
    ])
}

fn solid_measurement_json(m: Option<&crate::clear::Measurement>) -> Json {
    use crate::clear::Measurement;
    match m {
        Some(Measurement::Bounded(i)) => object([
            ("kind", "bounded".into()),
            ("lower", Json::Num(i.lower())),
            ("upper", Json::Num(i.upper())),
        ]),
        Some(Measurement::AtLeast(d)) => object([
            ("kind", "atLeast".into()),
            ("lower", Json::Num(*d)),
        ]),
        Some(Measurement::Unbounded) => object([("kind", "unbounded".into())]),
        None => object([("kind", "absent".into())]),
    }
}

fn solid_pose_json(p: &crate::diagnose::SolidPose) -> Json {
    let mut o = object([(
        "parameter",
        p.parameter().map(Json::Num).unwrap_or(Json::Null),
    )]);
    match p.evaluation() {
        Err(reason) => {
            o.set("status", "failed".into());
            o.set("reason", reason.into());
        }
        Ok(e) => {
            let predicate = e.predicate();
            o.set("status", "valid".into());
            o.set("measurement", solid_measurement_json(Some(e.measurement())));
            o.set(
                "verdict",
                match e.holds() {
                    Some(true) => "holds",
                    Some(false) => "refuted",
                    None => "undecided",
                }
                .into(),
            );
            let mut required = object([
                ("kind", e.predicate_name().into()),
                (
                    "status",
                    match predicate {
                        crate::clear::Predicate::Satisfied => "satisfied",
                        crate::clear::Predicate::Refuted => "refuted",
                        crate::clear::Predicate::Unresolved(_) => "unresolved",
                    }
                    .into(),
                ),
            ]);
            if let crate::clear::Predicate::Unresolved(reason) = predicate {
                required.set("reason", reason.clone().into());
            }
            o.set("requiredPredicate", required);
            o.set("nearest", e.nearest().map_or(Json::Null, nearest_json));
            // only where the faceting left it undecided: how near the surfaces it was read, or why not
            match e.finer() {
                Some(Ok(to)) => o.set("readFinerTo", to.into()),
                Some(Err(why)) => o.set("notReadFiner", why.into()),
                None => {}
            }
        }
    }
    o
}

pub fn solid_claim_json(v: &crate::diagnose::SolidVerdict) -> Json {
    let mut o = object([
        ("statement", v.text().into()),
        ("text", solid_claim_text(v).into()),
        (
            "measured",
            // (a bound is no measurement: it is `measurement`'s alone)
            v.measured().filter(|_| v.measurement().and_then(crate::clear::Measurement::at_least).is_none())
                .map(Json::Num).unwrap_or(Json::Null),
        ),
        (
            "tolerance",
            v.tolerance().map(Json::Num).unwrap_or(Json::Null),
        ),
        ("measurement", solid_measurement_json(v.measurement())),
        ("nearest", v.nearest().map_or(Json::Null, nearest_json)),
        ("verdict", v.outcome().as_str().into()),
        (
            "method",
            if v.sweep().is_some() {
                "sampling"
            } else {
                "single-pose"
            }
            .into(),
        ),
        ("continuousProof", false.into()),
        ("validSamples", Json::Int(v.valid_samples().count() as i64)),
        (
            "poses",
            Json::Arr(v.poses().iter().map(solid_pose_json).collect()),
        ),
        (
            "counterexample",
            v.counterexample()
                .map(solid_pose_json)
                .unwrap_or(Json::Null),
        ),
    ]);
    match v.certified() {
        Some(Ok(by)) => o.set("certifiedTo", by.into()),
        Some(Err(why)) => o.set("notCertified", why.into()),
        None => {}
    }
    if let Some(sw) = v.sweep() {
        o.set("samples", Json::Int(v.samples() as i64));
        o.set(
            "failedSamples",
            Json::Arr(v.failed_samples().into_iter().map(Json::Num).collect()),
        );
        o.set(
            "coverage",
            object([
                ("parameter", sw.name().into()),
                ("from", Json::Num(sw.from())),
                ("to", Json::Num(sw.to())),
                ("dimension", sw.dimension().name().into()),
                (
                    "units",
                    if sw.dimension() == crate::units::Dim::ANGLE {
                        "degrees"
                    } else {
                        "user"
                    }
                    .into(),
                ),
                ("method", "uniform-inclusive".into()),
                ("attempted", Json::Int(v.samples() as i64)),
            ]),
        );
        set_held(&mut o, v.held());
    }
    if let Some(w) = v.worst() {
        o.set("worst", Json::Num(w));
    }
    o
}

/// A limit along a parameter (#74) as JSON: its constraint, what it runs over, whether it holds,
/// and each place it has least room at — a length in the document's unit, an angle in radians, as
/// a constraint's number is — whether it is touched there; or why it has no answer.
fn limit_json(sk: &Sketch, l: &crate::limits::Limited) -> Json {
    let mut o = object([
        ("id", Json::Int(l.id as i64)),
        ("over", Json::Str(l.over.name.clone())),
        ("from", l.over.from.into()),
        ("to", l.over.to.into()),
        ("holds", Json::Bool(l.holds())),
    ]);
    match &l.places {
        Ok(places) => o.set("places", Json::Arr(places.iter().map(|p| object([
            ("at", p.at.into()),
            ("reading", p.reading.into()),
            ("room", p.room.into()),
            ("touched", Json::Bool(p.room.abs() <= l.tol)),
        ])).collect())),
        Err(why) => o.set("unanswered", Json::Str(why.clone())),
    }
    set_held(&mut o, &crate::follow::held_beside(sk, &l.over.name));
    o
}

/// A number the bound of constraint `id` reads, in the document's unit or degrees.
fn bound_read(sk: &Sketch, id: u32, v: f64) -> String {
    let kind = sk.constraint(id).map_or(SpecKind::Length, |c| c.kind.dimension_kind());
    let v = crate::expr::reading(kind, v).parse().unwrap_or(v);
    kind.dim().number_text(v, sk.units)
}

/// An instant of the parameter limit `l` runs over, `t = 90deg`.
fn limit_at(sk: &Sketch, l: &crate::limits::Limited, t: f64) -> String {
    match sk.parameters.get(&l.over.name) {
        Some(p) => crate::follow::at_text(p, t, sk.units),
        None => format!("{} = {t}", l.over.name),
    }
}

/// **What a bound claimed reads** (`claim a distance(<= 40mm) b`), beside its verdict: `30mm`.  None
/// for any other claim.
pub fn claimed_bound_text(sk: &Sketch, id: u32) -> Option<String> {
    let c = sk.constraint(id).filter(|c| c.claim && c.bound.is_some())?;
    Some(format!("it reads {}", bound_read(sk, id, c.reading(sk).filter(|v| v.is_finite())?)))
}

/// **The limits claimed along a parameter** (`claim every t: …`), a line each: held, the place it
/// has least room at, or refuted, the place it fails by most at — read along the parameter as a
/// stated limit is, and no proof.
pub fn claims_over_texts(sk: &Sketch, d: &Diagnosis, said: &dyn Fn(u32) -> String) -> Vec<String> {
    d.claims_over.iter().map(|l| {
        let held = crate::follow::held_text(&crate::follow::held_beside(sk, &l.over.name));
        let what = said(l.id);
        let what = what.strip_prefix("claim ").unwrap_or(&what);
        let read = |v: f64| bound_read(sk, l.id, v);
        let at = |t: f64| limit_at(sk, l, t);
        let found = match (&l.places, l.worst()) {
            (Err(why), _) => format!("no answer: {why}"),
            (_, None) => "no answer".to_string(),
            (_, Some(w)) if l.holds() => {
                format!("holds, its least room at {}: it reads {}", at(w.at), read(w.reading))
            }
            (_, Some(w)) => format!("refuted at {}: it reads {}, {} past its edge", at(w.at),
                                    read(w.reading), read(-w.room)),
        };
        as_drawn(sk, &format!("claim every {}{held}: {what} — {found}", l.over.name))
    }).collect()
}

/// **The drawing's limits along a parameter, a line each** (#74): where one is only just met, the
/// least room of one met everywhere, and of one that is not, the worst place, how far short, and
/// what keeps it so — nothing free to move, or the limits already at their edges.  `said` is the
/// statement of a constraint, by its id.
pub fn limits_text(sk: &Sketch, d: &Diagnosis, said: &dyn Fn(u32) -> String) -> Vec<String> {
    let (limits, dof) = (&d.limits, d.dof);
    let mut out = Vec::new();
    let edge = |l: &crate::limits::Limited| l.holds() && !l.touched().is_empty();
    for l in limits {
        let read = |v: f64| bound_read(sk, l.id, v);
        let at = |t: f64| limit_at(sk, l, t);
        let held = crate::follow::held_text(&crate::follow::held_beside(sk, &l.over.name));
        let (what, over) = (said(l.id), format!("{}{held}", l.over.name));
        let line = match (&l.places, l.worst()) {
            (Err(why), _) => format!("limit has no answer over {over}: {what}: {why}"),
            (_, Some(w)) if !l.holds() => {
                let mut line = format!("limit broken over {over}: {what}: {} at {}, {} short",
                                       read(w.reading), at(w.at), read(-w.room));
                let others: Vec<String> = limits.iter()
                    .filter(|o| o.id != l.id && (edge(o) || !o.holds()))
                    .map(|o| format!("`{}`", said(o.id))).collect();
                line += &if crate::limits::movable(sk) == 0 {
                    "; no number of the drawing is free to move (`param h: Length`, given no \
                     value, is one)".to_string()
                } else if others.is_empty() {
                    "; its free numbers come no nearer from where they started".to_string()
                } else {
                    format!("; its free numbers come no nearer with {} to meet as well",
                            others.join(" and "))
                };
                line
            }
            (_, Some(_)) if edge(l) => {
                let places: Vec<String> = l.touched().iter().map(|p| at(p.at)).collect();
                format!("limit just met over {over}: {what}: at {}", places.join(", "))
            }
            (_, Some(w)) => format!("limit met over {over}: {what}: {} at the least, at {}",
                                    read(w.reading), at(w.at)),
            (_, None) => continue,
        };
        out.push(line);
    }
    // fewer places met than freedoms: another start may come to other numbers
    let met: usize = limits.iter().filter(|l| edge(l)).map(|l| l.touched().len()).sum();
    if met > 0 && dof > met as i64 {
        out.push("limits are met by other numbers too: these are the nearest to where the \
                  drawing's started".to_string());
    }
    out
}
