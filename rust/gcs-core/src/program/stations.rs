//! **The stations of face families a use of a face draws beside them** (#243, #1576): which link of a
//! chain one stands on, whether the drawing's one solve may stand it there, and where it starts.
use super::elaborate::Elab;
use super::{resolve, Again, Code, Diag};
use crate::boundary::{columns, reduced};
use crate::flatten::{Named, StationBeside};
use crate::ir::{Operation, Statement};
use crate::model::{EntKind, EntRef, Sketch};
use crate::solve::{solve, SolveOpts};
use crate::syntax::Sweep;
use std::collections::{BTreeMap, BTreeSet};

/// What `name`, absolute and dotted, names: an entity, or what is reached from one.
fn named(cx: &Elab<'_>, name: &str) -> Option<EntRef> {
    let (e, past) = cx.res.dotted(&name.split('.').collect::<Vec<_>>())?;
    resolve::operand_at(&cx.sk, e, &past).ok()?.ent()
}

/// The place on whichever of the paths `on` is nearest `p`, and how far it is: `None` where none
/// of them is a path the drawing reads.
fn nearest(cx: &Elab<'_>, on: &[String], p: [f64; 3]) -> Option<(f64, f64)> {
    on.iter().filter_map(|link| {
        let path = crate::path::Path::read(&cx.sk, named(cx, link)?).ok()?;
        let u = path.nearest(p).ok()?;
        Some((crate::space::norm(crate::space::sub(path.point(u), p)), u))
    }).min_by(|a, b| a.0.total_cmp(&b.0))
}

/// Every number `e` has: its own, a point's place in space with it, a plane's axes and normal.
fn numbers(sk: &Sketch, e: EntRef) -> Vec<u32> {
    let mut out = sk.entity_params(e);
    match e.kind {
        EntKind::Point => out.extend(sk.lift_of(e.i()).into_iter().flat_map(|k| sk.lifts[k].x)),
        EntKind::Frame => {
            let f = &sk.frames[e.i()];
            let axes = f.chart.iter().flat_map(|c| c.axes().into_iter().chain(c.normal));
            out.extend(axes.flat_map(|a| sk.entity_params(EntRef::new(EntKind::Axis, a as usize))));
        }
        _ => {}
    }
    out
}

/// How many steps a station is walked from where its family stands to where it starts.
const STEPS: usize = 8;

/// **Where a station beside its family starts** (#1576), once every row is stated: as the family's
/// own station is drawn, which faces the way its component's seeds turn it (`home`), walked along
/// from there to the place on its path nearest the point put on it, each step solved alone with
/// all else held as it is seeded.  A station's rows are met facing either way — a side is then the
/// one across from it — and only the way it is walked says which it is; and begun anywhere but at
/// the point, the solve brings the point to the station as much as the station to the point, along
/// the side and past the end of its link.  Where a step does not settle it starts from the last
/// that did.
pub(super) fn begun(cx: &mut Elab<'_>, stations: &[StationBeside]) {
    if cx.diags.iter().any(|d| d.severity() == super::Severity::Error) {
        return;
    }
    for s in stations {
        let Some(start) = &s.start else { continue };
        let point = start.on.as_ref().and_then(|(p, on)| Some((named(cx, p)?, on)));
        let point = point.filter(|(p, _)| p.kind == EntKind::Point);
        let sk = &cx.sk;
        let of = |e: EntRef| numbers(sk, e);
        let within = format!("{}.", s.station);
        let (made, others): (Vec<_>, Vec<_>) =
            cx.res.of.iter().partition(|(name, _)| name.starts_with(&within));
        // what the use says of the point is the drawing's to find
        let put: BTreeSet<u32> = point.iter().flat_map(|(p, _)| of(*p)).collect();
        let held: BTreeSet<u32> = others.into_iter().flat_map(|(_, &e)| of(e))
            .chain(sk.free_vars.values().copied()).collect();
        let mut own: BTreeSet<u32> = made.into_iter().flat_map(|(_, &e)| of(e))
            .filter(|q| !held.contains(q)).collect();
        // its rows, and what they read that nothing named has: a contact's place, a plane's origin
        let cols: Vec<(u32, Vec<u32>)> = sk.constraints.iter().filter(|c| c.states_rows())
            .map(|c| (c.id, columns(sk, c)))
            .filter(|(_, cols)| !cols.iter().any(|q| put.contains(q))).collect();
        let mut rows: BTreeSet<u32> = BTreeSet::new();
        loop {
            let before = rows.len();
            for (id, cols) in &cols {
                if !rows.contains(id) && cols.iter().any(|q| own.contains(q)) {
                    rows.insert(*id);
                    own.extend(cols.iter().filter(|q| !held.contains(q)));
                }
            }
            if rows.len() == before {
                break;
            }
        }
        // as the family's own is drawn, thing by thing
        let mut alone = reduced(sk, &rows, |q, fixed| fixed || !own.contains(&q)
            || sk.free_vars.get(&start.number) == Some(&q));
        for (name, &e) in cx.res.of.iter().filter(|(name, _)| name.starts_with(&within)) {
            let like = format!("{}.{}", start.home, &name[within.len()..]);
            let Some(&home) = cx.res.of.get(&like).filter(|h| h.kind == e.kind) else { continue };
            for (q, from) in of(e).into_iter().zip(of(home)).filter(|(q, _)| own.contains(q)) {
                alone.params[q as usize].value = sk.params[from as usize].value;
            }
        }
        let number = sk.free_vars.get(&start.number).copied();
        let at = point.and_then(|(p, on)| nearest(cx, on, sk.world_point(p.i())))
            .map(|(_, u)| u.clamp(start.ends.0, start.ends.1));
        let middle = 0.5 * (start.ends.0 + start.ends.1);
        let steps = if number.is_some() && at.is_some() { STEPS } else { 0 };
        let mut stood = None;
        for k in 0..=steps {
            if let Some(q) = number {
                let along = k as f64 / STEPS as f64;
                alone.params[q as usize].value = middle + (at.unwrap_or(middle) - middle) * along;
            }
            if !solve(&mut alone, SolveOpts::default()).settled() {
                break;
            }
            stood = Some(alone.get_x());
        }
        let Some(x) = stood else { continue };
        for q in own.into_iter().chain(number) {
            cx.sk.params[q as usize].value = x[q as usize];
        }
    }
}

/// **Which link of a chain each point put on a side of the family run over it starts by**
/// (#1576): the one nearest it where the drawing is seeded, the first of two as near, which is the
/// link the pass after reads the side on (`Walk::leg_read`).  Nothing where each is the first, as
/// this pass read it.
pub(super) fn links_begun(
    cx: &mut Elab<'_>, wanted: &[crate::flatten::LinkWanted],
    carried: &std::cell::RefCell<crate::model::Caches>,
) -> Result<(), Again> {
    let mut links = BTreeMap::new();
    for w in wanted {
        let Some(p) = named(cx, &w.point).filter(|e| e.kind == EntKind::Point) else { continue };
        let p = cx.sk.world_point(p.i());
        let mut best = (f64::INFINITY, 0);
        for (k, leg) in w.legs.iter().enumerate() {
            let Some((d, _)) = nearest(cx, leg, p) else { continue };
            if d < best.0 - 1e-9 * (1.0 + d) {
                best = (d, k);
            }
        }
        links.insert(w.key.clone(), best.1);
    }
    if links.values().all(|&k| k == 0) {
        return Ok(());
    }
    *carried.borrow_mut() = std::mem::take(&mut cx.sk.caches).carried();
    Err(Again::Faces(Named { links, ..Named::default() }))
}

/// The stations of face families drawn beside them for a use of a side (#243): one whose frame
/// cannot turn, or keeps level (`rated::rests_beside`), stands by its rows, and one that states
/// how it turns is refused at the use — what it is at a station is integrated from the family's
/// home, which the drawing's one solve does not.  Over a chain the frame is the one the links
/// before carry on, so it is known where it keeps level on each of them (`rated::levels`).
pub(super) fn beside(cx: &mut Elab<'_>, stations: &[StationBeside]) {
    /// What the station made, what of the drawing it did not, and each number a rate of its runs
    /// along.
    type Own = (BTreeSet<EntRef>, BTreeSet<EntRef>, BTreeSet<String>);
    let of = |cx: &Elab<'_>, station: &str| -> Own {
        let own = format!("{station}.");
        let (made, beside): (Vec<_>, Vec<_>) =
            cx.res.of.iter().partition(|(name, _)| name.starts_with(&own));
        let ents = |of: Vec<(&String, &EntRef)>| of.into_iter().map(|(_, &e)| e).collect();
        let overs = cx.sk.rates.iter()
            .filter(|r| r.over.starts_with(&own)).map(|r| r.over.clone()).collect();
        (ents(made), ents(beside), overs)
    };
    for s in stations {
        let own = format!("{}.", s.station);
        let (made, beside, overs) = of(cx, &s.station);
        // the frame the links before carry here
        let brought = overs.is_empty() || s.before.is_empty()
            || overs.iter().all(|o| crate::solid::rated::levels(&cx.sk, o, &made, &beside))
                && s.before.iter().all(|leg| {
                    let (made, beside, overs) = of(cx, leg);
                    overs.iter().all(|o| crate::solid::rated::levels(&cx.sk, o, &made, &beside))
                });
        for over in overs {
            let first = cx.sk.rates.iter().find(|r| r.over == over).map(|r| r.text.clone());
            let rests = match s.home {
                true => crate::solid::rated::rests_beside(&cx.sk, &over, &made, &beside),
                false => crate::solid::rated::rest_beside(&mut cx.sk, &over, &made, &beside),
            };
            let rests = rests.and(if brought { Ok(()) } else { Err(first.unwrap_or_default()) });
            if let Err(rate) = rests {
                cx.diags.push(Diag::new(Code::E040, s.span, None, crate::flatten::not_beside(
                    &s.face, &format!("`{}`: its frame turns along its path, and how far it has \
                                       turned is integrated from where the family stands: only \
                                       along a path in one plane, `up` square to that plane, is \
                                       it known at each station",
                                      rate.replace(&own, "")))));
                break;
            }
        }
    }
}

/// **A station reads geometry that stands still** as its family's parameter runs: it is solved
/// alone, with all else held where the drawing stands, so what the parameter moves would stand at
/// its interval's start in every station.  Refused, naming what moves and the station named, which
/// is of the drawing and is solved with it.
pub(super) fn reads_still(cx: &mut Elab<'_>, body: &[&Statement]) {
    for st in body {
        let Operation::Decl(d) = &st.kind else { continue };
        let Some(Sweep::Family(f)) = &d.sweep else { continue };
        let over = &f.swept.text;
        if f.held.is_none() || crate::follow::readers(&cx.sk, over).is_empty() {
            continue;
        }
        let sk = &cx.sk;
        let within: Vec<String> = f.held.iter().chain(f.legs.iter().map(|(h, _)| h))
            .map(|h| crate::model::station_prefix(h)).collect();
        let its = |name: &str| within.iter().any(|p| name.starts_with(p.as_str()));
        let made: BTreeSet<EntRef> = cx.res.of.iter().filter(|(n, _)| its(n))
            .flat_map(|(_, &e)| std::iter::once(e).chain(sk.children(e))).collect();
        let own: BTreeSet<u32> = made.iter().flat_map(|&e| numbers(sk, e)).collect();
        // what its rows are stated of, and the geometry its numbers are read off
        let rows = sk.constraints.iter()
            .filter(|c| c.states_rows() && columns(sk, c).iter().any(|q| own.contains(q)));
        let read = sk.held.iter().filter(|(n, _)| its(n)).filter_map(|(_, h)| Some(h.reads?.0));
        let given: Vec<EntRef> = rows.flat_map(|c| c.entities()).chain(read)
            .filter(|e| !made.contains(e)).collect::<BTreeSet<_>>().into_iter().collect();
        let sets: Vec<Vec<u32>> = given.iter()
            .map(|&e| numbers(sk, e).into_iter().filter(|q| !own.contains(q)).collect()).collect();
        let moves = crate::followed::moves(sk, over, &sets);
        if let Some((&e, _)) = given.iter().zip(moves).find(|(_, m)| *m) {
            let (of, face) = (&f.instance.component.text, crate::syntax::ref_text(&f.face));
            let what = super::rings::called(&cx.map, e);
            let m = format!("{what} moves as `{over}` runs, and a station written in place reads \
                the drawing where it stands: name the station, `st := {of}(…)`, and sweep \
                `st.{face}`");
            cx.diags.push(Diag::new(Code::E103, f.swept.span, Some(st.id), m));
        }
    }
}
