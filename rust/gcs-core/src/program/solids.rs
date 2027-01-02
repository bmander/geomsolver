//! Build faces and solids, then apply solid claims and placement.

use super::resolve::{Operand, Resolver};
use super::{Code, Diag, Made, SourceMap};
use crate::ir::{Decl, Kid, Operation as StmtKind, Statement as Stmt};
use crate::model::{EntKind, EntRef, Extent, Sense, Sketch, SolidDef};
use crate::style::Classes;
use crate::syntax::{Ref, Span, StmtId};
use std::collections::{BTreeMap, BTreeSet};
use std::ops::Range;

mod claims;
mod faces;
mod build;
mod past;
pub(super) use past::Past;
pub(super) use claims::{solid_claims, stretch};
use faces::{chain_face,validate_chain,build_face};
pub(super) use faces::{arcs_looped, arcs_turned_in};
use build::build_solid;
pub(super) use build::runs_back;
pub(super) use build::carry_legs;

/// Build faces and solids in dependency order, then fold body operations into stock solids.
#[allow(clippy::too_many_arguments)]
pub(super) fn solids(
    doc: &crate::syntax::Program,
    sk: &mut Sketch,
    res: &mut Resolver,
    map: &mut SourceMap,
    body: &[&Stmt],
    skip: &BTreeSet<StmtId>,
    probes: &mut super::regions::Probes,
    instances: &[crate::flatten::InstanceInfo],
    diags: &mut Vec<Diag>,
) {
    let has = body.iter().any(|st| {
        (matches!(&st.kind, StmtKind::Decl(d) if d.kind.spatial())
            || matches!(&st.kind, StmtKind::Chain(_))) && !skip.contains(&st.id)
    });
    if !has {
        return;
    }
    faces(sk, res, map, body, skip, probes, diags);
    build_solids(sk, res, map, body, skip, probes, diags);
    // solids named whole kept within sets that read no face — the hull in water — are the body over
    // those solids, kept in common with a region of the rest (#953), that region pushed past every
    // solid the document declares: never between two of them, where every solid declared after
    // would stand one further on than the terms already read of it say (#993's review, D1)
    let declared = sk.solids.len();
    for i in 0..declared {
        crate::solid::defined::trimmed(sk, i);
    }
    // before the body rule puts anything on the stock, so what it adds is added to the same
    // body whichever of the set's members is written first (#1911)
    stocks_ended(sk);
    for i in 0..declared {
        // and what is put in `union` with it, to the body those make (#1929)
        crate::solid::defined::own_set(sk, i);
    }
    body_rule(doc, sk, res, map, body, skip, diags);
    // one membership of a whole solid, `solid({ p | p in S })`, is `S`'s body, as `solid(S)` is,
    // wherever that makes nothing of itself (#993's review, R3)
    for i in 0..sk.solids.len() {
        crate::solid::defined::membership(sk, i);
    }
    // a body kept in common with what ends its stock, by the statements (`plate common body`)
    stocks_ended(sk);
    unended(sk, body, diags);
    layers(sk, map, diags);
    made_of_itself(sk, body, diags);
    // nor of its own faces, which are there only once it is made (#993)
    while let Some(i) = crate::solid::faces::reads_itself(sk) {
        let name = sk.solids[i].name.clone();
        diags.push(Diag::new(Code::E041, declared_at(body, &name), None, format!(
            "`{}` is made over faces it makes itself: what is read off a body's faces is made of \
             the body without it", super::public_path(&name))));
        sk.solids[i].def = SolidDef::Empty;
    }
    // and what a body read by a path past another names, now each is what it is made of (#1892)
    past::bodies_past(doc, sk, res, body, instances, &map.private_names, diags);
}

/// Every face, a chain closed into one included: bound and recorded with the lines it made,
/// or forgotten with them.
fn faces(
    sk: &mut Sketch,
    res: &mut Resolver,
    map: &mut SourceMap,
    body: &[&Stmt],
    skip: &BTreeSet<StmtId>,
    probes: &mut super::regions::Probes,
    diags: &mut Vec<Diag>,
) {
    for st in body {
        let chain_decl;
        let d = match &st.kind {
            StmtKind::Decl(d) => d.as_ref(),
            StmtKind::Chain(c) if !skip.contains(&st.id) => {
                if !validate_chain(sk, res, c, st, diags) {
                    if c.closed {
                        res_forget(res, probes, &c.name.key().text);
                    }
                    continue;
                }
                if !c.closed {
                    map.record(st, Made::Gauge);
                    continue;
                }
                chain_decl = chain_face(c);
                &chain_decl
            }
            _ => continue,
        };
        if d.kind != EntKind::Face || skip.contains(&st.id) {
            continue;
        }
        let name = d.name.key().text.clone();
        let first_line = sk.lines.len();
        match build_face(sk, res, d, &d.name.key().text, st.id, st.span, diags) {
            Some(i) => {
                let e = EntRef::face(i);
                map.bind(&name, e, d.name.named());
                map.record(st, Made::Ent(e));
                // The face made these lines.  Record them after their parent so source
                // reconciliation does not mistake them for newly drawn geometry.
                for li in first_line..sk.lines.len() {
                    map.record(st, Made::Ent(EntRef::line(li)));
                }
            }
            None => {
                // A refused loop must not leave unowned closing lines in the sketch.
                sk.lines.truncate(first_line);
                res_forget(res, probes, &name);
            }
        }
    }
}

/// One solid's declaration built, and what was built with it: the inline section it owns and that
/// section's closing lines.
struct Built<'a> {
    st: &'a Stmt,
    d: &'a Decl,
    faces: Range<usize>,
    lines: Range<usize>,
}

/// Every solid, bound and recorded with the inline section it owns and that section's closing
/// lines, or forgotten with them.
///
/// A solid may name one declared below it, by the place that one will have.  So **a refused solid
/// keeps its place until every solid is built** — its name bound to nothing — and what was built
/// over it is refused as it would be written below it; then the solids that stand are renumbered,
/// once, in everything that holds one.
fn build_solids(
    sk: &mut Sketch,
    res: &mut Resolver,
    map: &mut SourceMap,
    body: &[&Stmt],
    skip: &BTreeSet<StmtId>,
    probes: &mut super::regions::Probes,
    diags: &mut Vec<Diag>,
) {
    let base = sk.solids.len();
    let (mut built, mut refused) = (Vec::new(), BTreeSet::new());
    for st in body {
        let StmtKind::Decl(d) = &st.kind else { continue };
        if d.kind != EntKind::Solid || skip.contains(&st.id) {
            continue;
        }
        let e = EntRef::solid(sk.solids.len());
        let (first_face, first_line) = (sk.faces.len(), sk.lines.len());
        let said = diags.len();
        match build_solid(sk, res, map, d, st, probes, diags) {
            // where phase 1 put it: a solid makes nothing past itself while the solids are
            // built (a body kept within a half-space pushes its region once all are, `solids`)
            Some(i) => {
                debug_assert_eq!(i, e.i());
                res.of.insert(d.name.key().text.clone(), e);
            }
            None => {
                sk.faces.truncate(first_face);
                sk.lines.truncate(first_line);
                sk.solid(SolidDef::Empty, &d.name.key().text);
                refused.insert(e);
                note_refused(res, e, diags, said);
                strike(res, probes, e);
            }
        }
        built.push(Built { st: *st, d, faces: first_face..sk.faces.len(),
                           lines: first_line..sk.lines.len() });
    }
    // what was built over one refused is built again, now nothing is there, and so refused where
    // it names it — a region's set was struck with it, said once at the cause
    let stands = |refused: &BTreeSet<EntRef>, e: EntRef| (!refused.contains(&e)).then_some(e);
    while let Some(i) = (base..sk.solids.len()).find(|&i| {
        !refused.contains(&EntRef::solid(i))
            && sk.solids[i].def.remapped(&|e| stands(&refused, e)).is_none()
    }) {
        let (e, Built { st, d, .. }) = (EntRef::solid(i), &built[i - base]);
        refused.insert(e);
        let names = names_of(res, e);
        strike(res, probes, e);
        if let Some(crate::syntax::Sweep::Region { probe }) = &d.sweep {
            probes.refused.extend(res.lookup(probe).map(|p| p.i()));
        }
        let (faces, lines, solids) = (sk.faces.len(), sk.lines.len(), sk.solids.len());
        let said = diags.len();
        let again = build_solid(sk, res, map, d, st, probes, diags);
        note(res, names, diags, said);
        debug_assert!(again.is_none(), "a solid over a refused one was built");
        sk.faces.truncate(faces);
        sk.lines.truncate(lines);
        sk.solids.truncate(solids);
    }
    if !refused.is_empty() {
        let past = |e: EntRef| {
            stands(&refused, e)?;
            Some(match e.kind {
                EntKind::Solid => EntRef::solid(e.i() - refused.range(..e).count()),
                _ => e,
            })
        };
        let solids = sk.solids.split_off(base);
        sk.solids.extend((base..).zip(solids).filter_map(|(i, s)| {
            stands(&refused, EntRef::solid(i))?;
            Some(crate::model::SolidE { def: s.def.remapped(&past)?, ..s })
        }));
        sk.rides = std::mem::take(&mut sk.rides).into_iter()
            .filter_map(|(e, path)| Some((past(e)?, path))).collect();
        renumber(res, probes, &past);
    }
    for (i, Built { st, d, faces, lines }) in built.into_iter().enumerate() {
        let at = EntRef::solid(base + i);
        if refused.contains(&at) {
            continue;
        }
        let e = EntRef::solid(at.i() - refused.range(..at).count());
        map.bind(&d.name.key().text, e, d.name.named());
        // a given body (#993 stage 2) is no statement's: the document's `use` names it
        // and an edit never makes or moves it, so it has no site to keep
        if !matches!(d.sweep, Some(crate::syntax::Sweep::Given(_))) {
            map.record(st, Made::Ent(e));
        }
        // The solid owns its inline section and that section's closing lines.
        // Record the solid first, as source editing expects for every declaration.
        for fi in faces {
            map.record(st, Made::Ent(EntRef::face(fi)));
        }
        for li in lines {
            map.record(st, Made::Ent(EntRef::line(li)));
        }
    }
}

/// **The body rule**: `bore cut cyl`, `boss union cyl`, folded into the body they name.
fn body_rule(
    doc: &crate::syntax::Program,
    sk: &mut Sketch,
    res: &mut Resolver,
    map: &mut SourceMap,
    body: &[&Stmt],
    skip: &BTreeSet<StmtId>,
    diags: &mut Vec<Diag>,
) {
    // `bore cut cyl`, `boss union cyl`, folded into the body they name.  **Both are sets**, so
    // the order this walk meets them in cannot matter, and a document may write them anywhere.
    let mut stated = Vec::new();
    for st in body {
        if skip.contains(&st.id) {
            continue;
        }
        let StmtKind::SolidRel(r) = &st.kind else { continue };
        match body_operands(sk, res, r) {
            // **a given body is never extended** (#993 stage 2): it is the file's, and stays
            // nameable as given — the body a statement makes of it is named, and extended
            Ok((_, b)) if matches!(sk.solids[b.i()].def, SolidDef::Given(..)) => {
                let given = &r.body.root.text;
                // the fix in the author's own words: the statement as written there — a word of
                // their own (`drill bore bracket`) or the primitive — with the body named for the
                // given one; read through a formal, the body given in its place
                let then = match doc.span_text(r.span).and_then(|w| renamed(w, given, "part")) {
                    Some(fixed) => format!("then `{fixed}`"),
                    None => "and give `part` where it is given".to_string(),
                };
                // and where the same read would also have to be placed (E106 at the read, a
                // definition's body), that is not said as well: one cause, and the body made of
                // it the one fix
                let inside = |s: Span| r.span.lo <= s.lo && s.hi <= r.span.hi;
                diags.retain(|d| !(d.code == Code::E106 && inside(d.span)
                    && res.misplaced.get(&d.span).is_some_and(|p| p == given)));
                diags.push(Diag::within(Code::E080, r.span, st.id, never_extended(given,
                    &format!("this makes of it, `part := solid({given})`, {then}"))));
            }
            Ok((a, b)) => stated.push((*st, r.word, r.span, a, b)),
            // (a name nothing bears, said where the walk read it, is not said again)
            Err((Code::E101, span, _))
                if diags.iter().any(|d| d.code == Code::E101 && d.span == span) => {}
            Err((code, span, m)) => diags.push(Diag::within(code, span, st.id, m)),
        }
    }
    // **an empty body** (`solid()`) is its first `union` and the rest of them, so
    // a pattern joins every copy alike and none is the stock written apart
    let (mut taken, mut empty) = (BTreeSet::new(), BTreeSet::new());
    for i in 0..sk.solids.len() {
        if !matches!(sk.solids[i].def, SolidDef::Empty) {
            continue;
        }
        let first = stated.iter()
            .position(|(_, word, _, _, b)| *word == crate::syntax::BodyWord::Union && b.i() == i);
        match first {
            Some(k) => {
                sk.solids[i].def = SolidDef::Body { stock: stated[k].3.idx, on: Vec::new(),
                                                    through: Vec::new(), bound: Vec::new() };
                taken.insert(k);
            }
            None => {
                empty.insert(i);
                let name = sk.solids[i].name.clone();
                diags.push(Diag::new(
                    Code::E080,
                    declared_at(body, &name),
                    None,
                    format!("`{name}` is an empty body, and nothing is in `union` with it: \
                             write `x union {name}` for its material"),
                ));
            }
        }
    }
    for (k, (st, word, at, a, b)) in stated.into_iter().enumerate() {
        // the stock taken, and a body already refused as empty, join nothing more
        if taken.contains(&k) || empty.contains(&b.i()) {
            continue;
        }
        // **a swept solid that takes a feature is the body over its own sweep**: the name keeps
        // its index, so everything already reading it (a `through:` extent, a body's operand, a
        // view) reads the whole object, and the sweep moves to a stock of the same name, so a
        // face is called what it was (`plate.near`) whether or not anything stands on it; and a
        // body's own set, of two members or more, moves so under what is in `union` with it (#1929)
        let solids = sk.solids.len();
        // **the statement that would close a cycle is the one refused**, where it is written —
        // so a gesture writing it is refused at the gesture (#162 F4) — and the body is left as
        // the statements before it made it
        let joined = sk.join_body(b.i(), word, a.i());
        for made in solids..sk.solids.len() {
            map.also_made(b, EntRef::solid(made));
        }
        if let Err(why) = joined {
            diags.push(Diag::within(Code::E041, at, st.id, why));
            continue;
        }
        map.joined.entry((b.i(), a.i()))
            .or_insert(super::Site { stmt: st.id, span: st.span, path: super::InstPath(st.path.clone()) });
    }
}

/// Each body ended by what its set is kept within (`defined::stock_ended`), the ones that makes among
/// them.
fn stocks_ended(sk: &mut Sketch) {
    let mut i = 0;
    while i < sk.solids.len() {
        crate::solid::defined::stock_ended(sk, i);
        i += 1;
    }
}

/// A body swept over its whole roll, or a section through everything, that nothing bounds — cut from
/// no body with an end, nor kept in common with one or with plain sets that close it, itself, by a
/// copy or as part of a body: refused where it is declared, once, a solid its own set is made of
/// (`defined::trimmed`) by its name.
fn unended(sk: &mut Sketch, body: &[&Stmt], diags: &mut Vec<Diag>) {
    let mut said = BTreeSet::new();
    for i in crate::solid::defined::unended(sk) {
        let name = sk.solids[i].name.clone();
        if !said.insert(name.clone()) {
            continue;
        }
        let why = crate::solid::defined::unended_why(sk, i);
        diags.push(Diag::new(Code::E080, declared_at(body, &name), None, why));
        for s in sk.solids.iter_mut().filter(|s| s.name == name) {
            s.def = SolidDef::Empty;
        }
    }
    // and a copy or a body made of one that something ends, where nothing ends that (#1966)
    for (i, why) in crate::solid::endless::unended(sk) {
        let name = sk.solids[i].name.clone();
        if !said.insert(name.clone()) {
            continue;
        }
        diags.push(Diag::new(Code::E080, declared_at(body, &name), None, why));
        for s in sk.solids.iter_mut().filter(|s| s.name == name) {
            s.def = SolidDef::Empty;
        }
    }
}

/// `text`, one statement on one line, with each whole name `from` in it written `to` — `None`
/// where it has none (a name is read as the expression lexer reads one, `substitute_with`: never
/// part of a longer one, nor a member past a dot).
fn renamed(text: &str, from: &str, to: &str) -> Option<String> {
    let found = std::cell::Cell::new(false);
    let out = crate::flatten::substitute_with(text, |w| {
        (w == from).then(|| {
            found.set(true);
            to.to_string()
        })
    });
    found.get().then(|| out.split_whitespace().collect::<Vec<_>>().join(" "))
}

/// **A given body extended, refused** (#993 stage 2; E080, and the edit's refusal of a gesture
/// that would): `given` is the file's, never extended, and the fix is the body named of it —
/// `fix`, how the rest of the sentence reads.
pub(crate) fn never_extended(given: &str, fix: &str) -> String {
    format!("`{given}` is the body a file gives, and it is never extended: name the body {fix}")
}

/// **Strata in layers** (#183 F6, [0.149]): a body whose rounds name one another's faces laid
/// out so each reads the body as the rounds it names leave it (`solid::faces::layer`); rounds that
/// name each other said where the first of them is written.
fn layers(sk: &mut Sketch, map: &SourceMap, diags: &mut Vec<Diag>) {
    for (i, why) in crate::solid::faces::layer(sk) {
        let at = map.site_of(EntRef::solid(i)).map(|s| s.span).unwrap_or_default();
        diags.push(Diag::new(Code::E041, at, None, why));
    }
}

/// The two solids a body statement names, `what` and the body it joins — or why it names none.
fn body_operands(sk: &Sketch, res: &Resolver, r: &crate::syntax::SolidRel)
    -> Result<(EntRef, EntRef), (Code, Span, String)> {
    let (what, into, at) = (&r.what, &r.body, r.span);
    let (Some(a), Some(b)) = (res.lookup(what), res.lookup(into)) else {
        let miss = if res.lookup(what).is_none() { what } else { into };
        return Err((Code::E101, miss.span, format!("no such entity: `{}`", miss.root.text)));
    };
    // `A.body`: the solid a face path is of (#183 F5), `pad.boss.body` is `pad`
    let follow = |e: EntRef, r: &crate::syntax::Ref| match res.operand(sk, r) {
        Ok(super::resolve::Operand::Body(solid)) => Ok(solid),
        _ => super::resolve::follow_building(sk,res,e,r),
    };
    let (a,b) = follow(a,what).and_then(|a| follow(b,into).map(|b| (a,b)))
        .map_err(|m| (Code::E080, at, m))?;
    if a.kind != EntKind::Solid || b.kind != EntKind::Solid {
        let bad = if a.kind != EntKind::Solid { (what, a) } else { (into, b) };
        return Err((Code::E080, at, format!("`{}` relates solids, and `{}` is {}",
            r.word.as_str(), bad.0.root.text, bad.1.kind.a())));
    }
    if a.idx == b.idx {
        return Err((Code::E080, at, format!("`{0} {1} {0}` joins a solid to itself", into.root.text,
                                            r.word.as_str())));
    }
    Ok((a, b))
}

/// Where the declaration of the solid `name` is written, or nowhere.
fn declared_at(body: &[&Stmt], name: &str) -> Span {
    body.iter()
        .find(|st| matches!(&st.kind, StmtKind::Decl(d)
                            if d.kind == EntKind::Solid && d.name.key().text == name))
        .map(|st| st.span)
        .unwrap_or_default()
}

/// **A body may not be made of itself** — the term walk would not terminate, and the
/// document says something that is not about any object (§6.9).
fn made_of_itself(sk: &mut Sketch, body: &[&Stmt], diags: &mut Vec<Diag>) {
    for i in 0..sk.solids.len() {
        if let Some(why) = crate::solid::unmakeable(sk, i as u32, None) {
            let name = sk.solids[i].name.clone();
            let at = declared_at(body, &name);
            diags.push(Diag::new(
                Code::E041,
                at,
                None,
                why,
            ));
            // left standing but emptied, so nothing walks the cycle
            sk.solids[i].def = SolidDef::Empty;
        }
    }
}


/// Unbind a failed declaration and names that resolve to the same entity, so later
/// references cannot address another entity that inherited its index.
fn res_forget(res: &mut Resolver, probes: &mut super::regions::Probes, name: &str) {
    let Some(gone) = res.forget(name) else { return };
    renumber_sets(probes, &super::resolve::past(gone));
}

/// **A refused solid's names bound to nothing**, its place kept (`build_solids`).
fn strike(res: &mut Resolver, probes: &mut super::regions::Probes, gone: EntRef) {
    renumber(res, probes, &|e| (e != gone).then_some(e));
}

/// Every name solid `e` goes by.
fn names_of(res: &Resolver, e: EntRef) -> Vec<String> {
    res.of.iter().filter(|(_, x)| **x == e).map(|(n, _)| n.clone()).collect()
}

/// Solid `e` refused, its refusal said by what of `diags` is from `said` on.
fn note_refused(res: &mut Resolver, e: EntRef, diags: &[Diag], said: usize) {
    let names = names_of(res, e);
    note(res, names, diags, said);
}

/// The solid of `names` refused: where it says nothing of its own, its set was refused before it
/// (`Probes::refused`, #1952), and that is among what was said till then.  Nothing noted where
/// nothing was said.
fn note(res: &mut Resolver, names: Vec<String>, diags: &[Diag], said: usize) {
    let errors = |of: &[Diag]| -> Vec<_> {
        of.iter().filter(|d| d.severity() == super::Severity::Error).map(|d| (d.code, d.span))
            .collect()
    };
    let own = errors(&diags[said..]);
    let at = if own.is_empty() { errors(&diags[..said]) } else { own };
    if !at.is_empty() {
        res.refused.extend(names.into_iter().map(|n| (n, at.clone())));
    }
}

/// **What reads a solid that was refused adds nothing** (#1908): `bore cut w`, `w` refused where it
/// is written, found no `w`, and said so as well.  Each such error is dropped where the refusal it
/// follows from is still said, itself or through another solid's, so no document loses its only
/// one.  A name the flattener found missing is of no statement here (`Diag::stmt`), and is kept: a
/// component's body reading a name outside it is a mistake of its own.
pub(super) fn said_once(res: &Resolver, diags: &mut Vec<Diag>) {
    if res.refused.is_empty() {
        // (a name for nothing a solid is of was said by the flattener, of no statement, and by the
        // solid, alike, #1970: one statement in two instances is an error of each)
        let flat: BTreeSet<(u32, u32, String)> = diags.iter()
            .filter(|d| d.code == Code::E101 && d.stmt.is_none())
            .map(|d| (d.span.lo, d.span.hi, d.message.clone())).collect();
        diags.retain(|d| d.code != Code::E101 || d.stmt.is_none()
            || !flat.contains(&(d.span.lo, d.span.hi, d.message.clone())));
        return;
    }
    let words = |name: &str| {
        let public = |m: String| crate::vocab::public_words(&m);
        (public(format!("no such entity: `{name}`")), public(super::claimed::no_geometry(name)))
    };
    let named: Vec<(&String, (String, String))> =
        res.refused.keys().map(|n| (n, words(n))).collect();
    let follows = |d: &Diag| -> Option<&String> {
        if d.code != Code::E101 {
            return None;
        }
        named.iter().find(|(_, (missing, unmeasured))| {
            d.stmt.is_some() && d.message == *missing || d.message.ends_with(unmeasured.as_str())
        }).map(|(n, _)| *n)
    };
    let of: Vec<Option<&String>> = diags.iter().map(follows).collect();
    // the refused solids whose refusal stands in words of its own, and those that follow from one
    let mut said: BTreeSet<&String> = BTreeSet::new();
    loop {
        let before = said.len();
        for (n, at) in &res.refused {
            let stands = diags.iter().zip(&of).any(|(d, of)| at.contains(&(d.code, d.span))
                && of.is_none_or(|m| said.contains(m)));
            if stands {
                said.insert(n);
            }
        }
        if said.len() == before {
            break;
        }
    }
    // (and a name for nothing a solid is of was said by the flattener and by the solid, alike)
    let mut told: BTreeSet<(u32, u32, String)> = BTreeSet::new();
    let mut of = of.into_iter();
    diags.retain(|d| !of.next().flatten().is_some_and(|n| said.contains(n))
        && (d.code != Code::E101 || told.insert((d.span.lo, d.span.hi, d.message.clone()))));
}

/// Every name, and every set read, of what `map` moves, moved with it — a name of what it drops
/// unbound.
fn renumber(res: &mut Resolver, probes: &mut super::regions::Probes,
            map: &dyn Fn(EntRef) -> Option<EntRef>) {
    res.of = std::mem::take(&mut res.of).into_iter()
        .filter_map(|(n, e)| Some((n, map(e)?))).collect();
    renumber_sets(probes, map);
}

/// The sets already read name what they are over by where it was to be made, so they are
/// renumbered too — or a round's region over a body declared past a refused solid named the
/// region itself, and read itself without end (#952).  A set over what was refused is refused with
/// it, said once at the cause.
fn renumber_sets(probes: &mut super::regions::Probes, map: &dyn Fn(EntRef) -> Option<EntRef>) {
    for (&p, terms) in probes.terms.iter_mut() {
        let renumbered: Option<Vec<_>> = terms.iter().map(|t| {
            t.shape.remapped(&map).map(|shape| crate::model::RegionTerm { shape, ..t.clone() })
        }).collect();
        match renumbered {
            Some(r) => *terms = r,
            None => {
                terms.clear();
                probes.refused.insert(p);
            }
        }
    }
}

/// **Faces of two solids asked whether they meet** (#961, `flatten::Across`), refused at the
/// document's statement that asked — a round or a chamfer between a face of one solid and a face
/// of another it is not part of.  An edge is two faces of one body meeting, so the faces are
/// named through the body both are of: where one holds both (`wall` and `plate` unioned into
/// `part`), the names it gives them are said, which is what the author meant.
pub(super) fn across(sk: &Sketch, res: &Resolver, across: &[crate::flatten::Across],
                     diags: &mut Vec<Diag>) {
    for a in across {
        let [(sa, fa), (sb, fb)] = &a.faces;
        let solid = |abs: &str| res.of.get(abs).filter(|e| e.kind == EntKind::Solid).map(|e| e.i());
        let (pa, pb) = (super::public_path(sa), super::public_path(sb));
        let mut message = format!(
            "`{pa}.{fa}` and `{pb}.{fb}` are faces of two solids, and `{pa}` and `{pb}` are not \
             one body: an edge is where two faces of one body meet");
        let held = solid(sa).zip(solid(sb)).and_then(|(i, j)| {
            crate::solid::faces::one_body_of(sk, (i, fa), (j, fb))
        });
        match held {
            Some((body, [na, nb])) => {
                let body = sk.solid_name(body);
                message.push_str(&format!(
                    ", and both are faces of `{body}`: name them through it, `{body}.{na}` and \
                     `{body}.{nb}`"));
            }
            None => message.push_str(&format!(
                ", and no body is made of both: `{pa} union {pb}` makes `{pb}` one, its faces \
                 named through it")),
        }
        diags.push(Diag::new(Code::E103, a.at, None, message));
    }
}
