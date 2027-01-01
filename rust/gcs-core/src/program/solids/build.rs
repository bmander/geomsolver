//! Lower a resolved solid declaration into its typed solid definition.
use super::*;
use crate::syntax::{Arg, Sweep};

/// **A solid is a face swept, or a term over other solids** (§6.9).
pub(super) fn build_solid(
    sk: &mut Sketch,
    res: &Resolver,
    map: &SourceMap,
    d: &Decl,
    st: &Stmt,
    probes: &mut super::super::regions::Probes,
    diags: &mut Vec<Diag>,
) -> Option<usize> {
    let kids = d.children.first().map(Vec::as_slice).unwrap_or(&[]);
    let ops = operands(sk, res, d, kids, st, diags)?;
    let mut say = |code: Code, span: Span, m: String| {
        diags.push(Diag::within(code, span, st.id, m));
    };
    let sweep = d.sweep.as_ref().unwrap_or(&Sweep::Body);
    // a solid that rides, swept `from:`/`to:`, is a prism's words over a solid: what its frames
    // sweep is a reading over an interval (#391 S2), and `solid(…)`'s spelling of one is retired
    let rides = |sk: &Sketch| ops.len() == 1 && ops[0].kind == EntKind::Solid
        && sk.carriers(ops[0]).is_ok_and(|c| !c.is_empty());
    if matches!(sweep, Sweep::Prism { .. }) && rides(sk) {
        say(Code::E080, st.span, crate::syntax::SWEPT_RETIRED.into());
        return None;
    }
    // every number a solid carries is settled here and is never an unknown (`Extent`)
    let units = sk.units;
    let ext = |a: &crate::syntax::Arg, what: &str, dim: crate::units::Dim| extent(units, a, what, dim);
    // a prism's draft (#245): an angle, leaning its sides less than square to the face
    let draft = match sweep.draft().map(|a| ext(a, "draft", crate::units::Dim::ANGLE)) {
        None => None,
        Some(Err(m)) => { say(Code::E103, st.span, m); return None; }
        Some(Ok(e)) if e.value.abs() >= 90.0 => {
            say(Code::E080, st.span, format!("a draft of `{}` leans a side flat: a draft is less \
                                              than a right angle", e.text));
            return None;
        }
        Some(Ok(e)) => (e.value != 0.0).then(|| radians(e)),
    };
    // a set some motion sweeps a face into, read before its terms are taken
    let swept_into = match sweep {
        Sweep::Region { probe } => res.lookup(probe).and_then(|p| probes.terms.get(&p.i()))
            .is_some_and(|ts| ts.iter()
                .any(|t| matches!(t.shape, crate::model::RegionShape::Swept { .. }))),
        _ => false,
    };
    let def = match sweep {
        // a region: the bounds its set put on the probe, gathered as they were stated (§6.21)
        Sweep::Region { probe } => region(sk, res, probe, st, probes, &mut say)?,
        // a face of the drawing as a declared parameter runs (#398 B): a face family whose
        // station is the drawing itself
        Sweep::Swept { motion: None, over, .. } if over.declared && d.seen_from.is_none()
            && ops.len() == 1 && ops[0].kind == EntKind::Face => {
            drawn_family(sk, res, ops[0].idx, &over.name, &mut say)?
        }
        // and one carried by a frame along a path from where it is drawn (#243)
        Sweep::Swept { motion: Some(m), over, .. } if over.declared
            && ops.len() == 1 && ops[0].kind == EntKind::Face => {
            carried_family(sk, res, d, ops[0], m, over, &mut say)?
        }
        Sweep::Placed { .. } | Sweep::Swept { .. } | Sweep::Rolled { .. } => {
            match super::super::motions::seen(sk, res, d) {
                Ok(seen) => under_motion(sk, res, map, sweep, seen, &ops, st, &mut say)?,
                Err(why) => {
                    say(Code::E080, st.span, why);
                    return None;
                }
            }
        }
        // a mirror image (#1056): beside what it is the image of, no number of its own
        Sweep::Mirrored { axis } => match &ops[..] {
            [a] if a.kind == EntKind::Solid => SolidDef::Mirrored { source: a.idx, axis: *axis },
            _ => return None,
        },
        // through everything (#737): bounded by no body of its own, but by each it is cut from
        Sweep::Through => SolidDef::Through { face: one_face(&ops, st, &mut say)? },
        Sweep::Depth { depth, .. } => {
            let face = one_face(&ops, st, &mut say)?;
            let d = match ext(depth, "depth", crate::units::Dim::LENGTH) {
                Ok(d) => d,
                Err(m) => { say(Code::E103, st.span, m); return None; }
            };
            if d.value <= 0.0 {
                say(Code::E080, st.span,
                    "depth is a positive magnitude; use signed `from:` / `to:` ordinates for direction".into());
                return None;
            }
            SolidDef::Prism {
                face,
                from: Extent { text: format!("-({})", d.text), value: -d.value },
                to: Extent::at(0.0),
                draft,
            }
        }
        Sweep::Prism { from, to, .. } => {
            let Some(face) = one_face(&ops, st, &mut say) else { return None };
            let (a, b) = match (
                ext(from, "from", crate::units::Dim::LENGTH),
                ext(to, "to", crate::units::Dim::LENGTH),
            ) {
                (Ok(a), Ok(b)) => (a, b),
                (Err(m), _) | (_, Err(m)) => {
                    say(Code::E103, st.span, m);
                    return None;
                }
            };
            if (a.value - b.value).abs() <= 0.0 {
                say(Code::E080, st.span, "a prism swept nowhere is no solid".into());
                return None;
            }
            // a prism is a set (#737): no point is at least the greater and at most the lesser
            if a.value > b.value {
                say(Code::E080, st.span, format!("no point is at least `{}` and at most `{}` along \
                    the section's normal, so the prism's set is empty: write the lesser ordinate \
                    `from:`", a.text, b.text));
                return None;
            }
            SolidDef::Prism { face, from: a, to: b, draft }
        }
        Sweep::Revolve { axis, from, to } => {
            let face = one_face(&ops, st, &mut say)?;
            revolve(sk, res, &d.name.key().text, face, (axis, from.as_ref(), to.as_ref()), st, &mut say)?
        }
        Sweep::Body => body(&ops, kids, st, &mut say)?,
        Sweep::Family(f) => family(sk, res, f, &ops, st, &mut say)?,
        // the body a file gives (#993 stage 2), as the kernel read it, and where it is read: the
        // flattener declares one only where the file gave one (`flatten::given`)
        Sweep::Given(at) => {
            let body = at.file.body().as_ref().ok()?;
            let frame = match &at.frame {
                Some(f) => Some(res.entity(sk, f).filter(|e| e.kind == EntKind::Frame)?.idx),
                None => None,
            };
            let turns = at.turns.iter().map(|(about, k, n)| Some((res.entity(sk, about)?, *k, *n)))
                .collect::<Option<_>>()?;
            SolidDef::Given(body.clone(), crate::model::Stand { frame, turns })
        }
    };
    let i = sk.solid(def, &d.name.key().text);
    sk.solids[i].class = d.class.clone();
    sk.solids[i].written = written_name(d);
    // what it is made of (#510 P3), where the flattener found it a material it stated
    sk.solids[i].material = d.material.as_ref().map(crate::syntax::ref_text)
        .filter(|m| sk.materials.contains_key(m));
    // a sweep rides on its observer (#383): the material a generating cut leaves is the blank's
    // — and in a frame's block, whatever reads a motion there rides on that (#398 E)
    let seen = super::super::motions::seen(sk, res, d).unwrap_or_default();
    let reads = match sweep {
        Sweep::Swept { .. } | Sweep::Rolled { .. } => true,
        Sweep::Placed { .. } => seen.block,
        Sweep::Region { .. } => seen.block && swept_into,
        _ => false,
    };
    if reads {
        if let Some(path) = super::super::generated::observer_path(sk, res, seen) {
            sk.rides.insert(EntRef::solid(i), path);
        }
    }
    Some(i)
}

/// **A face family** (#243 L1): the face of the station the flattener drew, the running number it
/// held, and every entity the station is made of — what the family solves again at each station.
fn family(
    sk: &Sketch,
    res: &Resolver,
    f: &crate::syntax::FamilySpec,
    ops: &[EntRef],
    st: &Stmt,
    say: &mut impl FnMut(Code, Span, String),
) -> Option<SolidDef> {
    // over a chain, one face a leg (#243 L4)
    let faces: Vec<u32> = if f.legs.is_empty() {
        vec![one_face(ops, st, say)?]
    } else {
        if ops.len() != f.legs.len() || ops.iter().any(|e| e.kind != EntKind::Face) {
            say(Code::E080, st.span, "a face family over a chain sweeps one face a link".into());
            return None;
        }
        ops.iter().map(|e| e.idx).collect()
    };
    let (face, held) = (faces[0], f.held.clone()?);
    let ends = [&f.domain.0, &f.domain.1].map(|t| crate::expr::literal(&crate::expr::unhomed(t)));
    let [Some(a), Some(b)] = ends else {
        say(Code::E103, st.span, "a face family's interval is two numbers".into());
        return None;
    };
    // the station: every entity its instance made — every leg's — the face's edges (a closing
    // edge the face made itself among them), and what each is made of
    let prefixes: Vec<String> = match f.legs.is_empty() {
        true => vec![crate::model::station_prefix(&held)],
        false => f.legs.iter().map(|(h, _)| crate::model::station_prefix(h)).collect(),
    };
    let made = res.of.iter().filter(|(k, _)| prefixes.iter().any(|p| k.starts_with(p)))
        .map(|(_, &e)| e);
    let station = station(sk, made, &faces);
    // of it, what the drawing named or drew is the drawing's: the actuals its formals are bound to
    let outside = res.of.iter().filter(|(k, _)| !prefixes.iter().any(|p| k.starts_with(p)))
        .map(|(_, &e)| e);
    let own = own(sk, &station, outside);
    // its running number, one parameter axis (#391 S1): the formal's dimension, held where the
    // drawn station stands
    let dim = sk.held.get(&held).map_or(crate::units::Dim::SCALAR, |h| h.dim);
    Some(SolidDef::Family {
        face,
        station,
        own,
        over: crate::model::Running::new(held, dim, a, b),
        legs: legs(sk, res, &f.legs, &faces),
        under: None,
    })
}

/// **A face of the drawing swept as a declared parameter runs** (#398 B), `sweep(sec over s)`: a
/// face family whose station is the drawing itself, its running number the parameter, held where
/// the drawing stands — the interval's start (#391 S4) — and solved again at every other station.
/// What the face is drawn of, and what that reads, is what moves: every entity of the drawing is
/// the station's — of the instance whose body declares the parameter (`hull.v`), where one does —
/// and the part its face reaches is what each station solves (`solid::family`).
fn drawn_family(
    sk: &Sketch,
    res: &Resolver,
    face: u32,
    over: &crate::syntax::Name,
    say: &mut impl FnMut(Code, Span, String),
) -> Option<SolidDef> {
    let Some(running) = sk.parameters.get(&over.text).cloned() else {
        say(Code::E103, over.span, format!("`{}` names no parameter declared here",
                                           over.text));
        return None;
    };
    let body = over.text.rsplit_once('.').map_or(String::new(), |(p, _)| format!("{p}."));
    let made = res.of.iter().filter(|(k, _)| k.starts_with(&body)).map(|(_, &e)| e)
        .filter(|e| e.kind != EntKind::Motion);
    Some(SolidDef::Family { face, station: station(sk, made, &[face]), own: Vec::new(),
                            over: running, legs: Vec::new(), under: None })
}

/// **A face of the drawing carried along a path** (#243), `p in F at(under: f) s` for some `s`: the
/// family of the face as it stands where it is drawn, carried by the frame's motion at each value
/// of the path's own number, as a solid is (#880).
fn carried_family(
    sk: &mut Sketch,
    res: &Resolver,
    d: &Decl,
    face: EntRef,
    under: &crate::syntax::Ref,
    over: &crate::syntax::RunsOver,
    say: &mut impl FnMut(Code, Span, String),
) -> Option<SolidDef> {
    use super::super::motions;
    let read = motions::seen(sk, res, d)
        .and_then(|seen| motions::read_under(sk, res, Some(face), Some(under), seen,
                                             Some(over.name.text.as_str())));
    let m = match read {
        Ok(m) if along_paths(sk, m) => m,
        Ok(_) => {
            say(Code::E040, under.span, format!("a face is carried over a declared parameter by a \
                frame along a path: under a turn or a slide it is swept over an interval written \
                in place, `some {0} in (a, b)`", over.name.text));
            return None;
        }
        Err(why) => {
            say(Code::E080, under.span, why);
            return None;
        }
    };
    match drawn_family(sk, res, face.idx, &over.name, say)? {
        SolidDef::Family { face, station, own, over, legs, .. } => {
            Some(SolidDef::Family { face, station, own, over, legs, under: Some(m as u32) })
        }
        _ => unreachable!("a family"),
    }
}

/// A family's station: the entities `made`, the edges of its faces, and what each is made of,
/// each once and in order — never a face or a solid, which the family is read off.
fn station(sk: &Sketch, made: impl Iterator<Item = EntRef>, faces: &[u32]) -> Vec<EntRef> {
    let mut station: BTreeSet<EntRef> = made
        .chain(faces.iter().flat_map(|&fc| sk.faces[fc as usize].boundaries()
            .flat_map(|(edges, _)| edges.iter().copied())))
        .filter(|e| !matches!(e.kind, EntKind::Face | EntKind::Solid))
        .collect();
    let mut stack: Vec<EntRef> = station.iter().copied().collect();
    while let Some(e) = stack.pop() {
        for c in sk.children(e) {
            if !matches!(c.kind, EntKind::Face | EntKind::Solid) && station.insert(c) {
                stack.push(c);
            }
        }
    }
    station.into_iter().collect()
}

/// What of a family's `station` is made for it alone: all but what `outside` it is named, and what
/// that is made of.
fn own(sk: &Sketch, station: &[EntRef], outside: impl Iterator<Item = EntRef>) -> Vec<EntRef> {
    let mut own: BTreeSet<EntRef> = station.iter().copied().collect();
    let mut stack: Vec<EntRef> = outside.filter(|e| own.contains(e)).collect();
    while let Some(e) = stack.pop() {
        if own.remove(&e) {
            stack.extend(sk.children(e));
        }
    }
    own.into_iter().collect()
}

/// A family's legs over a chain (#243 L4), each its station's entities in the order of their
/// names under it: a name every leg's station has, then each entity's children in their order,
/// each entity once, so the legs' lists correspond entry for entry.
fn legs(sk: &Sketch, res: &Resolver, legs: &[(String, f64)], faces: &[u32])
    -> Vec<crate::model::FamilyLeg> {
    let prefixes: Vec<String> = legs.iter().map(|(h, _)| crate::model::station_prefix(h)).collect();
    let under = |p: &str| -> BTreeMap<&str, EntRef> {
        res.of.iter().filter_map(|(k, &e)| k.strip_prefix(p).map(|n| (n, e))).collect()
    };
    let named: Vec<BTreeMap<&str, EntRef>> = prefixes.iter().map(|p| under(p)).collect();
    let mut out = Vec::new();
    for (((held, at), &face), mine) in legs.iter().zip(faces).zip(&named) {
        let (mut ents, mut seen) = (Vec::new(), BTreeSet::new());
        for (name, &e) in mine {
            if !named.iter().all(|m| m.get(name).is_some_and(|o| o.kind == e.kind)) {
                continue;
            }
            for x in std::iter::once(e).chain(sk.children(e)) {
                if !matches!(x.kind, EntKind::Face | EntKind::Solid) && seen.insert(x) {
                    ents.push(x);
                }
            }
        }
        out.push(crate::model::FamilyLeg { face, held: held.clone(), at: *at, ents });
    }
    out
}

/// **A station a chain's later leg carries** (#363 S4): a family over a chain draws its station
/// on every link, but one that states a rate has its home on the first alone — on each later link
/// its frame is the one the last leg's flow carried across the joint, and its rows `initially`
/// hold nothing there.  So the drawing does not solve those stations: their rows are carried
/// (`Constraint::carried`, no row of the drawing) and their own parameters — each entity's, its
/// points' lifts, its planes' normals, its contacts' places — held where they were seeded
/// (`Sketch::carried`), until the leg's part frees them (`solid::family::part_of`).  Where the
/// guide ran along `up` there, the drawn station's turn about it was a freedom the drawing could
/// not hold.
pub(crate) fn carry_legs(sk: &mut Sketch) {
    let mut ents: BTreeSet<EntRef> = BTreeSet::new();
    for s in &sk.solids {
        let crate::model::SolidDef::Family { legs, .. } = &s.def else { continue };
        for leg in legs.iter().skip(1).filter(|l| crate::solid::rated::states_rates(sk, &l.held)) {
            ents.extend(leg.ents.iter().copied());
        }
    }
    if ents.is_empty() {
        return;
    }
    let mut params: BTreeSet<u32> = BTreeSet::new();
    for &e in &ents {
        params.extend(sk.entity_params(e));
        if e.kind == EntKind::Point {
            if let Some(k) = sk.lift_of(e.i()) {
                params.extend(sk.lifts[k].x);
            }
        }
        if e.kind == EntKind::Frame {
            if let Some(n) = sk.frames[e.i()].normal {
                params.extend(sk.entity_params(EntRef::new(EntKind::Axis, n as usize)));
            }
        }
    }
    for c in sk.constraints.iter_mut() {
        if c.states_rows() && c.entities().iter().any(|e| ents.contains(e)) {
            c.carried = true;
            params.extend(c.aux_params());
        }
    }
    for p in params {
        let q = &mut sk.params[p as usize];
        if !q.fixed {
            q.fixed = true;
            sk.carried.insert(p);
        }
    }
}

/// What a solid is written over, resolved: faces (one written in place built here) or solids —
/// or `None`, refused.
fn operands(
    sk: &mut Sketch,
    res: &Resolver,
    d: &Decl,
    kids: &[Kid],
    st: &Stmt,
    diags: &mut Vec<Diag>,
) -> Option<Vec<EntRef>> {
    let mut ops: Vec<EntRef> = Vec::new();
    for k in kids {
        let e = match k {
            Kid::Ref(r) if !r.path.is_empty() && res.chains.contains_key(&r.root.text) => {
                diags.push(Diag::within(
                    Code::E080, r.span, st.id,
                    format!("`{}` names a chain, not a member of that chain; \
                        its named links belong to the enclosing component", r.root.text),
                ));
                return None;
            }
            Kid::Face { decl: face, span } => {
                EntRef::face(build_face(sk, res, face, &d.name.key().text, st.id, *span, diags)?)
            }
            Kid::Ref(r) if res.chains.get(&r.root.text).is_some_and(|c| !c.closed) => {
                diags.push(Diag::within(
                    Code::E080, r.span, st.id,
                    format!("`{}` is an open chain: a sweep needs a closed loop; \
                        finish the chain with `-> close` or write `face({}, -> close)`",
                        r.root.text, r.root.text),
                ));
                return None;
            }
            Kid::Ref(r) => match res.lookup(r).ok_or_else(||
                format!("no such entity: `{}`",r.root.text))
                .and_then(|e| super::super::resolve::follow_building(sk,res,e,r)) {
                Ok(e) => e,
                Err(message) => {
                    diags.push(Diag::within(
                        Code::E101,
                        r.span,
                        st.id,
                        message,
                    ));
                    return None;
                }
            },
            Kid::Hint(_) | Kid::Trim { .. } => {
                diags.push(Diag::on(
                    Code::E080,
                    st,
                    "a solid is made of a face or of other solids".into(),
                ));
                return None;
            }
        };
        if e.kind == EntKind::Face && sk.faces.get(e.i()).is_none() {
            diags.push(Diag::on(Code::E080,st,"a sweep needs a built planar profile".into()));
            return None;
        }
        ops.push(e);
    }
    Some(ops)
}

/// A number a solid carries, settled in the document's units and checked to be of `dim`.
fn extent(
    units: crate::units::Units, a: &crate::syntax::Arg, what: &str, dim: crate::units::Dim,
) -> Result<Extent, String> {
    let crate::syntax::Arg::Dim { text, .. } = a else {
        return Err(format!("`{what}` is not a number"));
    };
    let v = crate::flatten::value_aff(text, &BTreeMap::new(), units)
        .and_then(|v| v.taken(dim, what))
        .map_err(|e| format!("`{text}`: {e}"))?;
    let text = crate::expr::explicit(text, dim, units, &|_| None)?;
    if !v.c.is_finite() { return Err(format!("`{what}` must be finite")); }
    Ok(Extent { text: text.trim().to_string(), value: v.c })
}

/// An angle's extent as the evaluator keeps it: read in degrees, kept in radians, its text as
/// written.
fn radians(e: Extent) -> Extent {
    Extent { text: e.text, value: e.value.to_radians() }
}

/// A region solid: the bounds its set put on the probe, gathered as they were stated (§6.21), and
/// the probe held.
fn region(
    sk: &mut Sketch,
    res: &Resolver,
    probe: &crate::syntax::Ref,
    st: &Stmt,
    probes: &mut super::super::regions::Probes,
    say: &mut impl FnMut(Code, Span, String),
) -> Option<SolidDef> {
    let Some(p) = res.lookup(probe).filter(|e| e.kind == EntKind::Point) else {
        let m = "a region solid lost the point its set was applied to";
        say(Code::E080, st.span, m.into());
        return None;
    };
    let mut terms = probes.terms.remove(&p.i()).unwrap_or_default();
    if let Err(m) = super::super::regions::fill_sets(sk, &mut terms, probes, p.i(), 0) {
        if let Some(m) = m {
            say(Code::E040, st.span, m);
        }
        return None;
    }
    if terms.is_empty() {
        // its set's relation refused already ([0.212]): said once
        if probes.refused.contains(&p.i()) {
            return None;
        }
        let m = "a solid is a region: a set whose body bounds a number (`std.sets.Ball`, not \
                 the sphere it bounds)";
        say(Code::E080, st.span, m.into());
        return None;
    }
    if let Err(m) = face_planes(sk, &mut terms) {
        say(Code::E040, st.span, m);
        return None;
    }
    crate::solid::defined::name_terms(sk, &mut terms);
    for q in sk.own_params(p) {
        sk.params[q as usize].fixed = true;
    }
    // a set that says what a sweep says is built as that sweep (#737), whoever wrote it — one under
    // a frame the drawing may move once what moves it is known (`motions::settle`)
    let swept = |t: &crate::model::RegionTerm| matches!(t.shape,
        crate::model::RegionShape::Swept { motion, .. }
            if super::super::motions::unsettled(sk, res, motion as usize));
    if terms.iter().any(swept) {
        return Some(SolidDef::Region { probe: p.idx, terms });
    }
    if let Some(def) = crate::solid::defined::recognised(sk, &terms) {
        return Some(def);
    }
    Some(SolidDef::Region { probe: p.idx, terms })
}

/// Each ordinate a region's set writes along a drawn face (#737 P1) made the ordinate along the
/// normal of the plane the face lies in, from that plane's origin — known now its face is built —
/// in the region's terms and in every set they measure from.
fn face_planes(sk: &Sketch, terms: &mut [crate::model::RegionTerm]) -> Result<(), String> {
    use crate::model::{RegionShape, Target};
    for t in terms {
        match &mut t.shape {
            // an ordinate written along a face before its plane was known
            RegionShape::Plane { along, from, .. } if along.kind == EntKind::Face => {
                let f = sk.faces.get(along.i()).ok_or("a region's face is not built")?;
                let Some((p, origin)) = crate::solid::defined::face_plane(sk, along.idx) else {
                    return Err(format!("`{}` is drawn in no plane, so it has no normal for an \
                                        ordinate along it", f.name));
                };
                *along = EntRef::frame(p);
                *from = origin;
            }
            RegionShape::Outside { set } => {
                if let Target::Set { terms, .. } = set.as_mut() {
                    face_planes(sk, terms)?;
                }
            }
            // a join's sets, a face's among them where a point `some` binds is on one ([0.212])
            RegionShape::Join { of } => {
                for t in of.iter_mut() {
                    if let Target::Set { terms, .. } = t {
                        face_planes(sk, terms)?;
                    }
                }
            }
            RegionShape::Measured { of } => {
                for (target, _) in of.iter_mut() {
                    match target {
                        Target::Set { terms, .. } => face_planes(sk, terms)?,
                        // the distance from a drawn face's plane
                        Target::Ent(e) if e.kind == EntKind::Face => {
                            let f = sk.faces.get(e.i()).ok_or("a region's face is not built")?;
                            let Some(p) = f.plane else {
                                return Err(format!("`{}` is drawn in no plane, so it has no \
                                                    plane to measure from", f.name));
                            };
                            *e = EntRef::frame(p as usize);
                        }
                        _ => {}
                    }
                }
            }
            _ => {}
        }
    }
    Ok(())
}

/// Whether motion `m` reads a frame along a path: one itself, its inverse, or either side of one
/// frame seen from another.
fn follows_path(sk: &Sketch, m: usize, depth: usize) -> bool {
    use crate::model::MotionDef;
    let on = |k: u32| depth < 64 && follows_path(sk, k as usize, depth + 1);
    match sk.motions.get(m).map(|m| &m.def) {
        Some(MotionDef::Guided { .. }) => true,
        Some(&MotionDef::Relative { source, observer }) => on(source) || on(observer),
        Some(&MotionDef::Inverse { of }) => on(of),
        _ => false,
    }
}

/// **A number of a path's roll says its unit** (#880): a frame along a path is read a radian for
/// each unit of the path's own number, so a bare `1`, which a roll reads in degrees, would stop a
/// 57th of the way along.  Nothing is nothing in either.
fn said_in_an_angle(units: crate::units::Units, a: &Arg) -> Result<(), String> {
    let Arg::Dim { text, .. } = a else { return Ok(()) };
    let text = &crate::expr::unhomed(text);
    match crate::flatten::value_aff(text, &BTreeMap::new(), units) {
        Ok(v) if v.dim.is_scalar() && v.c != 0.0 => {
            let t = text.trim();
            let said = match t.parse::<f64>() {
                Ok(_) => format!("{t}rad"),
                Err(_) => format!("({t}) * 1rad"),
            };
            Err(format!("`{t}` has no unit, and a frame along a path is read at an angle, a \
                         radian for each unit of the path's own number: write `{said}`"))
        }
        _ => Ok(()),
    }
}

/// A solid under a named motion: placed at one pose (`at:`), swept over an interval, or rolled
/// through a body's material (#271, found after the solve).
fn under_motion(
    sk: &mut Sketch,
    res: &Resolver,
    map: &SourceMap,
    sweep: &Sweep,
    seen: super::super::motions::Seen<'_>,
    ops: &[EntRef],
    st: &Stmt,
    say: &mut impl FnMut(Code, Span, String),
) -> Option<SolidDef> {
    let (Sweep::Placed { motion, .. } | Sweep::Swept { motion, .. } | Sweep::Rolled { motion, .. }) =
        sweep else { unreachable!() };
    if ops.len() != 1 || ops[0].kind != EntKind::Solid {
        say(Code::E080,st.span,"a frame's motion moves one solid; a face swept as a parameter runs \
            is a face family, `solid({ p | some s: p in face at s })` over a declared `param s` \
            (#398, #737)".into());
        return None;
    }
    // drawn in a jointed frame (#391 S3), `tool in f`: placed by the frame's joint at its value,
    // whatever the tool rides on — a driven frame's joint itself, the value worked out where the
    // drawing stands (#391 S5); otherwise the frame it is carried by, named or the one it rides
    // on, seen from the one named, where one is (#383)
    let drawn_in = matches!(sweep, Sweep::Placed { at: crate::syntax::Arg::Word(w), .. }
        if w == crate::syntax::DRAWN_IN);
    // slid along a line or an axis (#1056), `tool at(along: l) d`: from where it is drawn, too
    let slid = matches!(sweep, Sweep::Placed { along: true, .. });
    // what a sweep's number is: an angle, or what a declared parameter was declared
    use crate::units::Dim;
    let dim = match sweep {
        Sweep::Swept { over, .. } if over.declared => {
            sk.parameters.get(&over.name.text).map_or(Dim::ANGLE, |p| p.dim)
        }
        _ => Dim::ANGLE,
    };
    let read = match motion.as_ref().filter(|_| drawn_in || slid) {
        Some(l) if slid => super::super::motions::slide(sk, res, l),
        Some(f) => super::super::motions::at_value(sk, res, f)
            .map(|m| super::super::motions::undriven(sk, m)),
        // over a number that is no angle, which only a frame along a path takes (refused below)
        None if dim != Dim::ANGLE => super::super::motions::read_under(sk, res, Some(ops[0]),
            motion.as_ref(), seen, match sweep {
                Sweep::Swept { over, .. } => Some(over.name.text.as_str()),
                _ => None,
            }),
        // a sweep over a declared parameter reads a frame the drawing moves as it runs (#398 F)
        None => super::super::motions::reading_of(sk, res, Some(ops[0]), motion.as_ref(),
            seen, match sweep {
                Sweep::Swept { over, .. } => super::super::motions::declared(Some(over))
                    .map(str::to_string),
                // at an instant, the one parameter declared where it stands
                Sweep::Placed { .. } => super::super::motions::sole(sk, map, st),
                _ => None,
            }.as_deref()),
    };
    let no_angle = |over: &crate::syntax::RunsOver| format!("`{0}` is no angle: a reading over the \
        roll runs over an angle, or under a frame along a path over the path's own number, a \
        `Scalar`, and a face of the drawing swept over it is a face family, \
        `solid({{ p | some {0}: p in face at {0} }})`", over.name.text);
    let m = match read {
        Ok(m) => EntRef::new(EntKind::Motion, m),
        Err(message) => {
            // a number that is no angle, with no frame named to read it
            if let (Sweep::Swept { over, .. }, None, true) = (sweep, motion, dim != Dim::ANGLE) {
                say(Code::E103, over.name.span, no_angle(over));
                return None;
            }
            say(Code::E080, motion.as_ref().map_or(st.span, |m| m.span), message);
            return None;
        }
    };
    // a pose or a bound of the roll, in degrees: along a path a number with no unit is refused
    let along_path = follows_path(sk,m.i(),0);
    let degrees = |a: &Arg,what: &str| {
        if along_path { said_in_an_angle(sk.units,a)?; }
        extent(sk.units,a,what,crate::units::Dim::ANGLE)
    };
    let angle = |a: &Arg,what: &str| degrees(a,what).map(radians);
    Some(match sweep {
        // the value worked out where the drawing stands: a parameter it reads at its instant
        Sweep::Placed {..} if drawn_in => {
            let value = motion.as_ref().and_then(|f| super::super::motions::value_of(sk,res,f));
            let Some((text,_)) = value else { return None };
            let at = match super::super::motions::value_now(sk,&text) {
                Ok(v) => Extent {text:text.trim().to_string(),value:v.to_radians()},
                Err(message) => { say(Code::E103,st.span,message); return None; }
            };
            SolidDef::Placed {source:ops[0].idx,motion:m.idx,at}
        }
        Sweep::Placed {at,..} => {
            // a slide's length is a degree of its motion's roll for each of the drawing's units
            // (`motions::slide`), its text as written
            let length = |a: &crate::syntax::Arg| {
                if let (Some(l),crate::syntax::Arg::Dim {text,..}) = (motion,a) {
                    super::super::motions::slid(sk,l,text)?;
                }
                extent(sk.units,a,"at",crate::units::Dim::LENGTH).map(radians)
            };
            let span = match at {
                crate::syntax::Arg::Dim {span,..} if slid => *span,
                _ => st.span,
            };
            let at = match if slid { length(at) } else { angle(at,"at") } {
                Ok(at) => at,
                Err(message) => { say(Code::E103,span,message); return None; }
            };
            SolidDef::Placed {source:ops[0].idx,motion:m.idx,at}
        }
        Sweep::Swept {from,to,over,..} => {
            // the roll is an angle; under a frame along a path a declared parameter may be the
            // path's own number (#880), a `Scalar` read as it is written
            if dim != Dim::ANGLE && !(dim == Dim::SCALAR && along_paths(sk, m.i())) {
                say(Code::E103, over.name.span, no_angle(over));
                return None;
            }
            // an interval of the shared roll (#391 S1), named as written (S2); read in radians
            let number = |a: &Arg,what: &str| match dim {
                Dim::SCALAR => extent(sk.units,a,what,dim),
                _ => degrees(a,what),
            };
            let roll = match (number(from,"from"),number(to,"to")) {
                (Ok(a),Ok(b)) => crate::model::Running::new(over.name.text.clone(),dim,
                    a.value,b.value),
                (Err(message),_) | (_,Err(message)) => { say(Code::E103,st.span,message); return None; }
            };
            let [a,b] = roll.radians();
            if a >= b {
                say(Code::E080,st.span,"a continuous motion sweep needs increasing angular \
                    bounds; read one pose at an instant, `tool at θ`".into());
                return None;
            }
            SolidDef::Swept {source:ops[0].idx,motion:m.idx,roll:crate::model::Roll::Stated(roll)}
        }
        // the whole roll (#271, #737): found after the solve, through each body it is cut from
        Sweep::Rolled {..} => {
            SolidDef::Swept {source:ops[0].idx,motion:m.idx,roll:crate::model::Roll::Through}
        }
        _ => unreachable!(),
    })
}

/// Whether motion `m` runs over a path's own number: a frame along a path (#398 C), its motion
/// undone, or one such seen from another (`follows_path` asks whether any frame of it does).
fn along_paths(sk: &Sketch, m: usize) -> bool {
    use crate::model::MotionDef;
    match sk.motions.get(m).map(|m| &m.def) {
        Some(MotionDef::Guided { .. }) => true,
        Some(&MotionDef::Inverse { of }) => along_paths(sk, of as usize),
        Some(&MotionDef::Relative { source, observer }) => {
            along_paths(sk, source as usize) && along_paths(sk, observer as usize)
        }
        _ => false,
    }
}

/// A face turned about a line or an axis (§6.9), over the interval `std.solids.Revolution`'s
/// `from:` and `to:` say: a revolution where it lies in the face's own plane, one end of the
/// interval nothing (`model::turn_between`), and else the region the set says, the face's patch
/// swept by the turn (`RegionShape::Swept`, `solid::carried`).  `name` is the solid's.
fn revolve(
    sk: &mut Sketch,
    res: &Resolver,
    name: &str,
    face: u32,
    (axis, from, to): (&crate::syntax::Ref, Option<&Arg>, Option<&Arg>),
    st: &Stmt,
    say: &mut impl FnMut(Code, Span, String),
) -> Option<SolidDef> {
    let found = res.entity(sk, axis);
    let Some(ax) = found else {
        say(Code::E101, axis.span, format!("no such entity: `{}`", axis.root.text));
        return None;
    };
    let fp = sk.faces[face as usize].plane;
    // **a line in the face's plane turns it as drawn**; any other is read as the set says it, the
    // face's points at every roll of the interval (#49 item 8), where the drawing stands
    let within = match ax.kind {
        EntKind::Line => [sk.lines[ax.i()].p1, sk.lines[ax.i()].p2].iter()
            .all(|&p| sk.plane_of(p as usize).map(|x| x as u32) == fp),
        // an axis in space lies in the plane where the plane's own axes say so, or where
        // what holds both says so now; one the solve moves is read where it is evaluated
        EntKind::Axis => axis_may_lie_in(sk, fp, ax.i()),
        _ => {
            say(Code::E081, axis.span,
                format!("a face turns about a line or an axis, and `{}` is {}",
                    axis.root.text, ax.kind.a()));
            return None;
        }
    };
    // **the interval, read as numbers** (#747): `from:` and `to:` as written, left out `0deg`
    // and `360deg` — one end nothing, and how far and which way are what the ends evaluate to,
    // never what their text looks like
    let end = |a: Option<&Arg>, what: &str, or: Extent| match a {
        None => Ok(or),
        Some(a) => extent(sk.units, a, what, crate::units::Dim::ANGLE).map(radians),
    };
    let ends = (end(from, "from", Extent { text: "0deg".into(), value: 0.0 }),
                end(to, "to", Extent { text: "360deg".into(), value: std::f64::consts::TAU }));
    let (a, b) = match ends {
        (Ok(a), Ok(b)) => (a, b),
        (Err(m), _) | (_, Err(m)) => {
            say(Code::E103, st.span, m);
            return None;
        }
    };
    if a.value > b.value {
        say(Code::E040, st.span, runs_back(&a.text, &b.text));
        return None;
    }
    if a.value == b.value {
        say(Code::E080, st.span, "a revolution turned nowhere is no solid".into());
        return None;
    }
    if !within {
        if square_to(sk, fp, ax) {
            say(Code::E081, axis.span, format!("`{}` runs square to the face's plane, and a face \
                turned about it slides on itself and sweeps no volume", axis.root.text));
            return None;
        }
        let motion = super::super::motions::reading(sk, res, axis, Default::default(), None);
        let motion = match motion {
            Ok(m) => m as u32,
            Err(why) => {
                say(Code::E081, axis.span, why);
                return None;
            }
        };
        let probe = sk.point3([0.0; 3], true, &format!("{}#probe", name)) as u32;
        let shape = crate::model::RegionShape::Swept { motion, roll: [a.value, b.value], face };
        return Some(SolidDef::Region { probe, terms: vec![super::super::relations::held(shape)] });
    }
    let Some((value, sense)) = crate::model::turn_between(a.value, b.value) else {
        say(Code::E080, st.span, format!("a revolution turns from its face, and neither `{}` \
            nor `{}` is nothing: one end of `from:`/`to:` is 0deg", a.text, b.text));
        return None;
    };
    // how far, as the end that is not nothing says it — a magnitude, so an end below nothing
    // negated — and a whole turn as none
    let sweep = match (value == std::f64::consts::TAU, sense) {
        (true, _) => Extent::whole(),
        (false, Sense::Cw) => Extent { text: crate::syntax::negated(&a.text), value },
        (false, Sense::Ccw) => Extent { text: b.text, value },
    };
    Some(SolidDef::Revolve { face, axis: ax, sweep, sense })
}

/// What a turn whose ends run from the greater roll to the lesser is told, `a` and `b` as written: a
/// turn is an interval of the roll (#737), and no roll is in that one ([0.353]).
pub fn runs_back(a: &str, b: &str) -> String {
    format!("no roll is at least `{a}` and at most `{b}`: a turn runs `from:` the lesser roll `to:` \
        the greater, so one the other way round from its face is `from: -90deg, to: 0deg`")
}

/// A body over other solids: the first its stock, the rest in `union` with it.  **An empty body**,
/// `solid()` (§6.9 [0.99]), is nothing yet: `body_rule` makes it the body whose stock is its
/// first `union`, before any statement is joined.
fn body(
    ops: &[EntRef],
    kids: &[Kid],
    st: &Stmt,
    say: &mut impl FnMut(Code, Span, String),
) -> Option<SolidDef> {
    let mut solids = Vec::new();
    for (e, k) in ops.iter().zip(kids) {
        if e.kind != EntKind::Solid {
            let at = match k {
                Kid::Ref(r) => r.span,
                _ => st.span,
            };
            say(
                Code::E080,
                at,
                format!("a body is made of solids, and this is {}", e.kind.a()),
            );
            return None;
        }
        solids.push(e.idx);
    }
    // `solid()`: nothing in the brackets, so nothing the body is made of yet
    let Some((stock, on)) = solids.split_first() else {
        return Some(SolidDef::Empty);
    };
    Some(SolidDef::Body { stock: *stock, on: on.to_vec(), through: Vec::new(), bound: Vec::new() })
}

/// The one face a swept solid is written over.
fn one_face(
    ops: &[EntRef],
    st: &Stmt,
    say: &mut impl FnMut(Code, Span, String),
) -> Option<u32> {
    match ops.first() {
        Some(e) if e.kind == EntKind::Face && ops.len() == 1 => Some(e.idx),
        Some(e) if e.kind != EntKind::Face => {
            say(
                Code::E080,
                st.span,
                format!("a swept solid is written over a face, and this is {}", e.kind.a()),
            );
            None
        }
        _ => {
            say(Code::E080, st.span, "a swept solid is written over one face".into());
            None
        }
    }
}

/// Whether `ax`, a line or an axis, stands square to plane `plane` (a face's, `None` the page) for
/// good: nothing the solve moves places either, and it does now.  One the solve may move is read
/// where it is evaluated (`solid::carried`).
fn square_to(sk: &Sketch, plane: Option<u32>, ax: EntRef) -> bool {
    use crate::space::{cross, norm, sub, unit};
    let still = |p: u32| {
        sk.point_fixed(p as usize) && sk.plane_of(p as usize).is_none_or(|v| sk.plane_fixed(v))
    };
    let d = match ax.kind {
        EntKind::Line => {
            let l = &sk.lines[ax.i()];
            if !still(l.p1) || !still(l.p2) {
                return false;
            }
            sub(sk.world_point(l.p2 as usize), sk.world_point(l.p1 as usize))
        }
        _ => {
            let x = &sk.axes[ax.i()];
            if !super::super::views::held(sk, &x.d) {
                return false;
            }
            x.d.map(|q| sk.params[q as usize].value)
        }
    };
    if norm(d) == 0.0 || plane.is_some_and(|p| !sk.plane_fixed(p as usize)) {
        return false;
    }
    let n = plane.map_or(crate::plane::Basis::page(), |p| sk.basis(p as usize)).normal();
    norm(cross(unit(d), n)) <= 1e-9
}

/// Whether axis `ax` may lie in plane `plane` (a face's, `None` the page): it is one of the plane's
/// own axes; or nothing the solve moves places either, and it lies there now; or the solve may
/// put it there, which the evaluation reads (`Sketch::revolve_axis`).
fn axis_may_lie_in(sk: &Sketch, plane: Option<u32>, ax: usize) -> bool {
    let own = plane.map(|p| &sk.frames[p as usize]);
    if own.is_some_and(|pl| [pl.u, pl.v].contains(&(ax as u32))) {
        return true;
    }
    let (x, held) = (&sk.axes[ax], super::super::views::held);
    let still = held(sk, &x.d) && sk.axis_stands_still(ax)
        && plane.is_none_or(|p| sk.plane_fixed(p as usize));
    !still || sk.axis_in(plane, ax).is_some()
}

/// A solid's name as the document writes it (`SolidE::written`, #760), where a block's copies
/// stand on the way: its public path (`public_path`, each copy an index on the declaration it
/// holds — `drill` in `repeat 6 { … }`, `#7.1.drill`, is `drill[1]`; the `pad` of an instance
/// `joint` there `joint[1].pad`).  A word's solid (`DeclName::Key`) is none, nor one whose name
/// holds no copy.
fn written_name(d: &Decl) -> Option<String> {
    let crate::syntax::DeclName::Copy(name) = &d.name else { return None };
    let written = crate::vocab::written_path(&name.text);
    (written != name.text).then_some(written)
}
