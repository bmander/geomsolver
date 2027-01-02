//! **What a region's set defines, recognised from its terms** (#737): a solid is `solid(SET)`,
//! the points inside a set, and the language has no prism, draft or revolution of its own.  Those
//! are words of `std.solids` written in Solvent; a set that says what one of them says — by its
//! terms, whoever wrote them, never by the word's name — is built as the evaluator's sweep of the
//! same points (`SolidDef::Prism`, `SolidDef::Revolve`), exactly, its faces named by the rule
//! below.  A set none of these entries recognises stays a region (`solid::region`), read by its
//! field and built exactly where the region's own routes build it.  Which facts make which sweep
//! is `solid::says`'s table, which the flattener's reader of a set's text fills too (#744).
//!
//! **The rule a set's bounds name its faces by**, which a hand-written set obeys as `std`'s words
//! do: a section's sides are named by the edges they are swept from; of two ordinates along the
//! section's normal the greater bounds the cap `near` and the lesser the cap `far`; a turn short of
//! a whole one is capped `start` where its interval begins and `end` where it ends.
//!
//! | the region's terms | built as |
//! |---|---|
//! | `p inside sec` (`Section`), an ordinate along `sec`'s normal at least `a` and one at most `b` | `Prism { face: sec, from: a, to: b }` |
//! | the same, an ordinate written along a held axis or line square to `sec`'s plane, from a held point (#310) | the same (`along_the_normal`) |
//! | the same, and `distance(p, beyond) − distance(p, within) ≥ tan θ · distance(p, sec's plane)` over `beyond := { q \| q outside sec }`, `within := { q \| q inside sec }` | `Prism { …, draft: θ }` |
//! | `p coincident(under: m, over t in (a, b)) sec` (`Swept`: a face's patch), `m` a turn about a line in `sec`'s plane, one end of the interval nothing | `Revolve { face: sec, axis, sweep: b − a, sense }` |
//! | `p inside sec` alone, unbounded along its normal | `Through { face: sec }`, naming no body: bounded by every body it is cut from (#746) |
//! | `p inside A` and `p inside`/`p outside` other solids, or `p outside { q \| q outside a; q outside b }`, each solid named whole | `Body { stock, on, through, bound }` |
//! | `p inside A` (and other solids named whole, kept or cut) with terms that read no face — a half-space, `p in water` — and with any number of `or`s, of solids and of such terms | `Body` over the same solids, kept in common with a region of the other terms of the same name, and with each `or` past the first (`trimmed`, #953, #1953) |
//! | `p inside sec` and half-spaces that leave it an end short | `Body` over the prism through everything, kept in common with a region of them (`trimmed`, #1953) |

use crate::fmath::Det;
use crate::model::{EntKind, EntRef, Extent, RegionShape, RegionTerm, Roll, Sketch, SolidDef, SolidE};
use crate::vocab::Cmp;
use super::says::{once, Says, Shape};
use std::collections::BTreeMap;

type V = [f64; 3];

/// The sweep a region's terms define, where an entry recognises them; `None` otherwise.  Every
/// number recognised is stated: a term reading an unknown of the drawing stays the region's.
pub fn recognised(sk: &Sketch, terms: &[RegionTerm]) -> Option<SolidDef> {
    swept(sk, terms).or_else(|| swept(sk, &along_the_normal(sk, terms)?))
        .or_else(|| boolean(terms))
}

/// The solid whose whole material a term is within (`Cmp::Le`) or outside (`Cmp::Ge`) — `p
/// inside A`, `p outside A`, `A` a solid named bare — where it is one.
fn whole(t: &RegionTerm) -> Option<(u32, Cmp)> {
    let RegionShape::FaceSide { face } = &t.shape else { return None };
    let bare = face.path.is_whole() && !face.surface && !face.smooth;
    (bare && t.hi.is_none() && t.cmp != Cmp::In && stated(t)? == 0.0).then_some((face.solid, t.cmp))
}

/// **A Boolean of solids** (#737 P3): the points inside a solid `A` and every solid in common with
/// it, outside every solid cut from it — or, for `A`'s place, outside what is outside each of
/// several (`{ q | q outside a; q outside b }`): their union.  Built as the body term over the
/// same solids (`SolidDef::Body`): the stock, what is in union with it, what cuts it, what it is in
/// common with — so `solid({ p | p inside plate; p outside bore })` is `plate` with `bore` cut
/// from it, whichever is written.
fn boolean(terms: &[RegionTerm]) -> Option<SolidDef> {
    let (mut united, mut within, mut cut) = (Vec::new(), Vec::new(), Vec::new());
    for t in terms {
        if let RegionShape::Outside { set } = &t.shape {
            let crate::model::Target::Set { terms: inner, .. } = set.as_ref() else { return None };
            if t.cmp != Cmp::Le || stated(t)? != 0.0 || !united.is_empty() || inner.len() < 2 {
                return None;
            }
            for u in inner {
                let (s, Cmp::Ge) = whole(u)? else { return None };
                united.push(s);
            }
            continue;
        }
        match whole(t)? {
            (s, Cmp::Le) => within.push(s),
            (s, _) => cut.push(s),
        }
    }
    // the stock: the first of a union, else the first solid it is within
    let (stock, on, bound) = match united.split_first() {
        Some((&s, rest)) => (s, rest.to_vec(), within),
        None => {
            let (&s, rest) = within.split_first()?;
            if rest.is_empty() && cut.is_empty() {
                return None;
            }
            (s, Vec::new(), rest.to_vec())
        }
    };
    Some(SolidDef::Body { stock, on, through: cut, bound })
}

/// **One membership of a whole solid is that solid's body** (#993's review, R3): solid `i`, a
/// region whose one term keeps it within a solid `S` named whole and nothing more — `solid({ p |
/// p in S })` — made the body whose stock is `S`, as `solid(S)` is: two spellings of one set, one
/// solid, its faces named and built as the body's.  Asked once the body rule has joined every
/// body (the elaborator's), since a region within `S`'s faces reads them as `S`'s other terms
/// leave it (its stratum, `faces::cached`): where `S` is made of `i` — a shell's cavity, within the
/// body it is then cut from (`std.rounds`'s `shell`) — the body of `S` would be made of itself,
/// and the set is that stratum, which no body of `S`'s says, so `i` stays the region.  `false`,
/// leaving `i` as it is, for any other set.
pub fn membership(sk: &mut Sketch, i: usize) -> bool {
    let Some(SolidDef::Region { terms, .. }) = sk.solids.get(i).map(|s| &s.def) else {
        return false;
    };
    let [t] = &terms[..] else { return false };
    let Some((s, Cmp::Le)) = whole(t) else { return false };
    if s as usize == i || super::reaches(sk, s, i as u32) {
        return false;
    }
    sk.solids[i].def = SolidDef::Body { stock: s, on: Vec::new(), through: Vec::new(), bound: Vec::new() };
    true
}

/// **A body trimmed by sets that read no face** (#953): solid `i`, a region whose terms keep it
/// within one solid named whole or more (`p in hull`), outside any others named whole, and within
/// terms that read no face (`p in water`, a half-space) — the hull in water.  It is made the body
/// over those solids, kept in common with a region of the other terms, which is pushed as a solid
/// of the same name (as `Sketch::as_body` pushes a sweep's own stock), so its faces are named from
/// it with no step of their own: the hull's `immersed.low`, the waterplane's `immersed.water`.
/// It is pushed past the last solid, so the elaborator asks this once every solid the document
/// declares is built: between two, it would move every solid after it one on from where the
/// terms already read of them say they stand.  The region alone may be unbounded — a half-space is — and is bounded by the material it is
/// kept with (`kept_endless`), as a prism through everything is by what it is cut from.
///
/// **Each `or` of it is a body of its members** (#1953): the first the stock and what is in union with
/// it, as `boolean` lays one out, every other a body pushed alike and kept in common with it.  A
/// member said as a plain set is a region pushed; and an `or` with a member *outside* a solid, `q
/// in a or q not in b`, is the outside of `b` less `a`, so it cuts that away and adds nothing.
///
/// **A set outside solids and within none has no end** (#1968): its stock is the region its plain terms
/// are, or one of no terms, all of space, ended as any tool with none is (`kept_endless`); and an `or`
/// of plain sets alone that has none is a body of them alike.
///
/// **A section kept within plain sets that leave it an end short** (#1953) is the prism through
/// everything kept in common with them, which ends where that does.
///
/// `false`, leaving `i` as it is, for any other set.
pub fn trimmed(sk: &mut Sketch, i: usize) -> bool {
    let Some(SolidDef::Region { probe, terms }) = sk.solids.get(i).map(|s| s.def.clone()) else {
        return false;
    };
    let solids = sk.solids.len();
    match laid_out(sk, i, probe, &terms) {
        Some(def) if matches!(def, SolidDef::Body { .. }) => {
            sk.solids[i].def = def;
            true
        }
        _ => {
            sk.solids.truncate(solids);
            false
        }
    }
}

/// A set's terms by what each says: the solids named whole it is within, those it is outside, the
/// terms that read no face, and of each `or` what the points outside it all hold.
#[derive(Default)]
struct Said {
    within: Vec<u32>,
    cut: Vec<u32>,
    rest: Vec<RegionTerm>,
    or: Vec<Vec<RegionTerm>>,
}

impl Said {
    fn of(terms: &[RegionTerm]) -> Option<Said> {
        let mut said = Said::default();
        said.add(terms).then_some(said)
    }

    fn add(&mut self, terms: &[RegionTerm]) -> bool {
        terms.iter().all(|t| {
            match (whole(t), &t.shape) {
                (Some((s, Cmp::Le)), _) => self.within.push(s),
                (Some((s, _)), _) => self.cut.push(s),
                (None, RegionShape::Outside { set }) => {
                    let crate::model::Target::Set { terms, .. } = set.as_ref() else { return false };
                    if t.hi.is_some() || stated(t) != Some(0.0) || terms.is_empty() { return false }
                    match t.cmp {
                        Cmp::Le => self.or.push(terms.clone()),
                        // outside the outside of a set is within it
                        Cmp::Ge => return self.add(terms),
                        Cmp::In => return false,
                    }
                }
                _ if super::faces::reads_faces(&t.shape) => return false,
                _ => self.rest.push(t.clone()),
            }
            true
        })
    }

    /// Whether the set is one `trimmed` reads: it names a solid whole.
    fn names_a_solid(&self) -> bool {
        !self.within.is_empty() || !self.cut.is_empty()
            || self.or.iter().any(|or| Said::of(or).is_some_and(|o| o.names_a_solid()))
    }
}

/// What solid `i`'s set `terms` is made as, its parts pushed past the last solid; `None` where it, or a
/// part of it, is none `trimmed` reads.
fn laid_out(sk: &mut Sketch, i: usize, probe: u32, terms: &[RegionTerm]) -> Option<SolidDef> {
    let said = Said::of(terms)?;
    if !said.names_a_solid() {
        if said.or.is_empty() { return plain(sk, i, probe, said.rest) }
        // an `or` of plain sets is the region it is read as, where that has an end (#1968)
        if may_end(sk, terms) { return None }
    }
    let several = !said.or.is_empty();
    let (mut bound, mut cut, mut ors) = (said.within, said.cut, Vec::new());
    for or in &said.or {
        let out = Said::of(or)?;
        if !out.within.is_empty() {
            // outside what is within those and outside the rest
            cut.push(part(sk, i, probe, or)?);
            continue;
        }
        let mut members = Vec::new();
        for t in or {
            members.push(match whole(t) {
                Some((s, _)) => s,
                None => part(sk, i, probe, &t.turned()?)?,
            });
        }
        ors.push(members);
    }
    // the stock: the first `or`'s, else the first solid it is within
    let mut ors = ors.into_iter();
    let (stock, on) = match ors.next() {
        Some(mut first) => { let s = first.remove(0); (Some(s), first) }
        None if bound.is_empty() => (None, Vec::new()),
        None => (Some(bound.remove(0)), Vec::new()),
    };
    for mut or in ors {
        let stock = or.remove(0);
        bound.push(pushed(sk, i, SolidDef::Body { stock, on: or, through: Vec::new(), bound: Vec::new() }));
    }
    let mut kept = None;
    if !said.rest.is_empty() {
        // beside an `or`, and as the stock, what the region's own reading has no better of
        if (several || stock.is_none()) && !measured(sk, &said.rest) { return None }
        let def = plain(sk, i, probe, said.rest)?;
        kept = Some(pushed(sk, i, def));
    } else if stock.is_none() {
        // outside solids and within nothing: all of space less them (#1968)
        kept = Some(pushed(sk, i, SolidDef::Region { probe, terms: Vec::new() }));
    }
    let stock = match stock {
        Some(s) => { bound.extend(kept); s }
        None => kept?,
    };
    // one membership alone is `membership`'s, asked once every body is joined
    (!(on.is_empty() && cut.is_empty() && bound.is_empty()))
        .then_some(SolidDef::Body { stock, on, through: cut, bound })
}

/// The solid the set `terms` is, for a body made of it: the one it names whole, or one pushed.
fn part(sk: &mut Sketch, i: usize, probe: u32, terms: &[RegionTerm]) -> Option<u32> {
    if let [t] = terms {
        if let Some((s, Cmp::Le)) = whole(t) { return Some(s) }
    }
    if Said::of(terms).is_some_and(|s| !s.names_a_solid()) && !measured(sk, terms) { return None }
    let def = match boolean(terms) { Some(def) => def, None => laid_out(sk, i, probe, terms)? };
    Some(pushed(sk, i, def))
}

/// Whether plain sets and `or`s of them, `terms`, have an end or may once the drawing is solved: they close
/// a region, an `or` within a box where each of its members is.  `true` for a term read otherwise, whose own
/// reading says so.
fn may_end(sk: &Sketch, terms: &[RegionTerm]) -> bool {
    fn ways(sk: &Sketch, terms: &[RegionTerm]) -> Option<Vec<Way>> {
        let mut out = Vec::new();
        for t in terms {
            let RegionShape::Outside { set } = &t.shape else {
                out.extend(sides_about(sk, t)?.iter().map(Side::way));
                continue;
            };
            let (crate::model::Target::Set { terms: or, .. }, Cmp::Le) = (set.as_ref(), t.cmp) else { return None };
            let mut every = true;
            for u in or {
                every &= Unsolved::Ended.closes(&ways(sk, &u.turned()?)?, &[]);
            }
            if every {
                let axis = |k: usize, s: f64| (std::array::from_fn(|q| if q == k { s } else { 0.0 }), true);
                out.extend((0..3).flat_map(|k| [axis(k, 1.0), axis(k, -1.0)]));
            }
        }
        Some(out)
    }
    ways(sk, terms).is_none_or(|w| Unsolved::Ended.closes(&w, &[]))
}

/// What a set of `terms` that name no solid is made as: what an entry recognises it as, a section
/// its other terms leave an end short as the prism through everything kept in common with a region
/// of them, and any other the region it is.
fn plain(sk: &mut Sketch, i: usize, probe: u32, terms: Vec<RegionTerm>) -> Option<SolidDef> {
    if let Some(def) = recognised(sk, &terms) { return Some(def) }
    let section = |t: &RegionTerm| match t.shape {
        RegionShape::Section { face } if held(t) => Some(face),
        _ => None,
    };
    let (sections, rest): (Vec<_>, Vec<_>) = terms.iter().cloned().partition(|t| section(t).is_some());
    let [face] = sections.iter().filter_map(section).collect::<Vec<_>>()[..] else {
        return Some(SolidDef::Region { probe, terms });
    };
    let mut about: Vec<Way> = Vec::new();
    for t in &rest {
        let Some(sides) = sides_about(sk, t) else {
            return Some(SolidDef::Region { probe, terms });
        };
        about.extend(sides.iter().map(Side::way));
    }
    // split only where no solve closes it: its directions may be the drawing's to turn yet
    if Unsolved::Ended.closes(&about, &section_ways(sk, face)) {
        return Some(SolidDef::Region { probe, terms });
    }
    let stock = pushed(sk, i, SolidDef::Through { face });
    let rest = pushed(sk, i, SolidDef::Region { probe, terms: rest });
    Some(SolidDef::Body { stock, on: Vec::new(), through: Vec::new(), bound: vec![rest] })
}

/// Whether each of `terms` is a plain set whose end is read of it, or they are what an entry
/// recognises, or a section among the first.
fn measured(sk: &Sketch, terms: &[RegionTerm]) -> bool {
    recognised(sk, terms).is_some() || terms.iter().all(|t|
        matches!(t.shape, RegionShape::Section { .. }) && held(t) || super::region::planes_about(sk, t).is_some())
}

/// A solid of `def` pushed past the last as one of solid `i`'s own: of its name, so its faces take no
/// step for it, and of its instance, as what an instance's solids are made of is the instance's —
/// under a key of its own there, the same in every instance, so that none is taken for solid `i`
/// (`model::Binding`).
fn pushed(sk: &mut Sketch, i: usize, def: SolidDef) -> u32 {
    let mut solid = crate::model::SolidE { material: None, def, own: [0; 3], ..sk.solids[i].clone() };
    if let Some(b) = &mut solid.binding {
        let part = format!("{}/", b.key);
        let made = sk.solids.iter().filter_map(|s| s.binding.as_ref())
            .filter(|c| c.at == b.at && c.key.starts_with(&part)).count();
        b.key = format!("{part}{made}");
    }
    sk.solids.push(solid);
    sk.solids.len() as u32 - 1
}

/// **Whether region solid `i` is a set of half-spaces ended by a body** (#953, `trimmed`; #1923, #1968):
/// every term an ordinate (`RegionShape::Plane`), and `i` in the set some body keeps in common with it, or
/// closed by none of its own terms and used as any other tool is (`kept_endless`) — bounded by that body's
/// material, not by anything of its own, so read with no end (`region::general`) and built over that
/// material's box (`bounded`, `Node::Half`).
pub fn kept_half(sk: &Sketch, i: usize) -> bool {
    let Some(SolidDef::Region { terms, .. }) = sk.solids.get(i).map(|s| &s.def) else {
        return false;
    };
    !terms.is_empty() && terms.iter().all(|t| matches!(t.shape, RegionShape::Plane { .. }))
        && (in_common(sk, i) || open(sk, terms) && ended_elsewhere(sk, i))
}

/// Whether some body keeps solid `i` in common with it.
fn in_common(sk: &Sketch, i: usize) -> bool {
    sk.solids.iter().any(|s| matches!(&s.def,
        SolidDef::Body { bound, .. } if bound.contains(&(i as u32))))
}

/// Whether something other than region solid `i`'s own terms ends it, as a prism through everything is
/// ended: a body it is cut from or kept with, itself, by a copy (#1968) or as material of a tool so used,
/// or plain sets that close about it (#1953).  **Where it is material of a body, or a copy of it is, that is
/// each such body's use and not its own**: `rod cut b` ends nothing of `rod union plate`, which is refused
/// (#1923).
fn ended_elsewhere(sk: &Sketch, i: usize) -> bool {
    let mut made = vec![i as u32];
    let (mut at, mut bodies) = (0, Vec::new());
    while let Some(&m) = made.get(at) {
        at += 1;
        for (b, s) in sk.solids.iter().enumerate() {
            let b = b as u32;
            match &s.def {
                SolidDef::Body { stock, on, .. } if *stock == m || on.contains(&m) => bodies.push(b as usize),
                def if super::document::copied(def).is_some_and(|(source, _)| source == m) && !made.contains(&b) =>
                    made.push(b),
                _ => {}
            }
        }
    }
    let used = |b: usize| !super::applied_to(sk, b).is_empty();
    match bodies.is_empty() {
        true => used(i),
        false => bodies.into_iter().all(used) || super::document::closed_about(sk, i),
    }
}

/// **A body kept within what has an end is ended by it, whichever of its members have none**
/// (#1911, #1935).  A tool with no end is ended by the bodies it cuts or is kept with
/// (`applied_to`), which neither a stock nor what is in union with one ever is, so solid `i` is
/// written over as the same set, its stock and what is in union with it each with an end:
///
/// * `{ q | q in slot; q in plate }`, `slot` a prism through everything, is `{ q | q in plate; q in
///   slot }`: the stock and the first of `bound` with an end change places, where nothing is in
///   union with the stock but what reads the body's own faces, and so acts after both
///   (`faces::stratum`).
/// * `{ q | q in slot or q in block; q in plate }` is `{ q | q in both or q in block; q in plate }`,
///   `both := { q | q in plate; q in slot }`: each member of the union with no end is kept within
///   that first one, as a body of its own pushed past the last solid under the same name
///   (`trimmed`), so its faces are named as they were.
///
/// **What plain sets it is kept within close about a member has an end already** (#1953): `{ q | q in slot
/// or q in block; q in low; q in high }`, two half-spaces across `slot`, is left as it is, and the
/// prism run past what they leave of it (`document::closings`).  Where nothing has an end for the stock,
/// something that is no plain set takes its place before one that is, and something of which a part has
/// an end before one of which none has, so what ends a tool is found whichever is written first.
///
/// Any other body is left as it is, and a member nothing ends is refused (`unended`).  One whose
/// numbers the drawing is still to find (`Unsolved`) stands on what is known to have an end, and
/// ends a member known to have none.
pub fn stock_ended(sk: &mut Sketch, i: usize) {
    let Some(SolidDef::Body { stock, on, bound, .. }) = sk.solids.get(i).map(|s| &s.def) else { return };
    let about: Vec<Way> = planes_of(sk, i as u32).iter().map(Side::way).collect();
    let all = |t| through(sk, t);
    let ended = |s: u32, unsolved| Ends { sk, unsolved, none: &all, every: true }.at(s, &about);
    let [on, _, late, _] = super::faces::stratum(sk, i, on.iter().copied(), []);
    let united: Vec<u32> = std::iter::once(*stock).chain(on).collect();
    if bound.is_empty() || united.iter().all(|&m| ended(m, Unsolved::Open)) {
        return;
    }
    let first = |unsolved| bound.iter().position(|&b| ended(b, unsolved));
    // what ends them, and which of them it ends
    let (k, none) = match (first(Unsolved::Open), first(Unsolved::Ended)) {
        (Some(k), _) => (k, Unsolved::Open),
        (None, Some(k)) => (k, Unsolved::Ended),
        (None, None) => {
            let some = |s: u32| Ends { sk, unsolved: Unsolved::Open, none: &all, every: false }.at(s, &[]);
            let set = |s: u32| matches!(sk.solids[s as usize].def, SolidDef::Region { .. });
            let [stock] = united[..] else { return };
            let better = |b: u32| some(b) && !some(stock) || set(stock) && !set(b);
            if let Some(k) = bound.iter().position(|&b| better(b)) {
                change_places(&mut sk.solids[i], k);
            }
            return;
        }
    };
    let endless: Vec<bool> = united.iter().map(|&m| !ended(m, none)).collect();
    if !endless.contains(&true) {
        return;
    }
    let by = bound[k];
    if let [_] = united[..] {
        change_places(&mut sk.solids[i], k);
        return;
    }
    own_no_more(&mut sk.solids[i], k);
    let mut members: Vec<u32> = united.into_iter().zip(endless).map(|(m, endless)| {
        if !endless {
            return m;
        }
        let def = SolidDef::Body { stock: by, on: Vec::new(), through: Vec::new(), bound: vec![m] };
        pushed(sk, i, def)
    }).collect();
    let SolidDef::Body { stock, on, .. } = &mut sk.solids[i].def else { unreachable!("a body") };
    *stock = members.remove(0);
    members.extend(late);
    *on = members;
}

/// Body `s` ended by the `k`th of what it is kept within: where that is a statement's, its own set has
/// no end alone, so no order of the two is kept (#1929).
fn own_no_more(s: &mut crate::model::SolidE, k: usize) {
    if k >= s.own[2] as usize {
        s.own = [0; 3];
    }
}

/// Body `s`'s stock and the `k`th of what it is kept within, each in the other's place.
fn change_places(s: &mut crate::model::SolidE, k: usize) {
    own_no_more(s, k);
    let SolidDef::Body { stock, bound, .. } = &mut s.def else { unreachable!("a body") };
    // the rest of them stand as they were written
    let by = bound.remove(k);
    bound.insert(0, std::mem::replace(stock, by));
}

/// **What a body's own set says, told from what statements will join to it** (#1929,
/// `SolidE::own`): every member solid `i` has now is its set's.  Asked once the sets are built and
/// before the body rule.
pub fn own_set(sk: &mut Sketch, i: usize) {
    if let SolidDef::Body { on, through, bound, .. } = &sk.solids[i].def {
        sk.solids[i].own = [on, through, bound].map(|s| s.len() as u32);
    }
}

/// **The tools through everything that nothing ends** (#737, #1911): a prism or a roll of no end
/// applied to no body (`applied_to`), or only to bodies of such tools — `{ q | q in slot; q in
/// other }`, each a prism through everything and the two running one way, ends neither, whichever is
/// written first.  One that plain sets, or the sides of a prism across it (#1968), close is no such tool
/// (`document::closed_about`).  One a body made of it would end is made of itself, which is another
/// refusal's to say (`reaches`).  Asked before the drawing is solved, so a set whose numbers it
/// is still to find is no reason to refuse one.
pub fn unended(sk: &Sketch) -> Vec<usize> {
    unended_as(sk, Unsolved::Ended)
}

/// Why solid `i` is refused on the drawing as it stands, a tool through everything that nothing ends there
/// (`unended`), in the same words: the solve may leave a set open that its hints did not tell of.
pub(super) fn open_as_it_stands(sk: &Sketch, i: usize) -> Option<String> {
    let any = Ends { sk, unsolved: Unsolved::No, none: &|t| through(sk, t), every: false };
    let ended = || super::applied_to(sk, i).iter().any(|&b| any.at(b, &[])) || super::document::closed_about(sk, i);
    (through(sk, i) && !ended() && unended_as(sk, Unsolved::No).contains(&i)).then(|| unended_why(sk, i))
}

/// Why tool `i`, which nothing ends, is refused.
pub fn unended_why(sk: &Sketch, i: usize) -> String {
    let name = &sk.solids[i].name;
    // (a set written in place has no name to write the cut by)
    let cut = match crate::vocab::said_path(name) {
        Some(name) => format!(" (`{name} cut body`)"),
        None => String::new(),
    };
    match sk.solids[i].def {
        SolidDef::Through { .. } => format!(
            "`{name}` is a prism through everything, which only the bodies it is cut from \
             bound: cut it from one{cut}, or bound it by two ordinates"),
        _ => format!(
            "`{name}` is what a body occupies under a motion at any roll, which only the \
             bodies it is cut from bound: cut it from one{cut}, or bound the \
             roll, `some t in (a, b)`"),
    }
}

fn unended_as(sk: &Sketch, unsolved: Unsolved) -> Vec<usize> {
    let mut left: Vec<usize> = (0..sk.solids.len())
        .filter(|&i| through(sk, i) && !super::reaches(sk, i as u32, i as u32)).collect();
    loop {
        // one ended by a body may be what ends the next
        let ended: Vec<usize> = left.iter().copied().filter(|&t| {
            // (one of which a part has an end ends it there: what has none is refused itself, and once)
            let ends = Ends { sk, unsolved, none: &|o| left.contains(&o), every: false };
            super::applied_to(sk, t).iter().any(|&b| ends.at(b, &[])) || super::document::closes_about(sk, t, unsolved)
        }).collect();
        if ended.is_empty() {
            return left;
        }
        left.retain(|t| !ended.contains(t));
    }
}

/// Whether solid `i` is a prism or a roll through everything, whose end is its bodies'.
pub(super) fn through(sk: &Sketch, i: usize) -> bool {
    matches!(sk.solids[i].def, SolidDef::Through { .. } | SolidDef::Swept { roll: Roll::Through, .. })
}

/// What a set is taken for whose terms may close it or not, by a number the drawing is still to find: a
/// cylinder's planes, where a point stated on one sets how far off it stands.
/// So are half-spaces whose directions the drawing may still turn (`Way`): a plane drawn square to a line
/// stands where its hint left it until the solve.  `No` is for a solved drawing, or one read as it stands.
#[derive(Clone, Copy, PartialEq)]
pub(super) enum Unsolved { Open, Ended, No }

impl Unsolved {
    /// Whether half-spaces facing `plain`, plain sets', and `section`, a prism's own, leave no way out.
    pub(super) fn closes(self, plain: &[Way], section: &[Way]) -> bool {
        let all = || plain.iter().chain(section);
        match self {
            Unsolved::No => close(all().map(|w| w.0)),
            Unsolved::Open => close(all().filter(|w| w.1).map(|w| w.0)),
            // (a prism has two ends, and no box fewer than four sides; the prism's own sides, said again of
            // the body it is in, are no more of them, #1968)
            Unsolved::Ended => close(all().map(|w| w.0)) || all().any(|w| !w.1)
                && plain.iter().filter(|w| !section.contains(w)).count() >= 2 && all().count() >= 4,
        }
    }
}

/// **Whether a solid has an end**: what is neither a tool `none` says has none nor a set its terms do not
/// close (`open`), `unsolved` one they are not yet known to.  A body has one where anything it is kept
/// within has, or all it is made of — `every`; or any of it, where what is asked is whether there is
/// material to end a tool by.  What reads a body's own faces ends nothing, being made of the body.
pub(super) struct Ends<'a> {
    pub sk: &'a Sketch,
    pub unsolved: Unsolved,
    pub none: &'a dyn Fn(usize) -> bool,
    pub every: bool,
}

impl Ends<'_> {
    /// Whether solid `i` has one within half-spaces whose normals are `about`, kept there by a body it
    /// is part of: a prism through everything between two across it has, and they no solid's.
    pub(super) fn at(&self, i: u32, about: &[Way]) -> bool {
        self.within(i, about.to_vec(), &mut BTreeMap::new())
    }

    /// `within`, solid `o` as solid `by` reads it, the half-spaces said where `by` stands.
    fn read(&self, o: u32, by: u32, about: &[Way], met: &mut Met) -> bool {
        let about = match super::document::read_by(self.sk, o, by).map(|p| p.inverse()) {
            Some(back) => about.iter().map(|&(n, _)| (back.vector(n), false)).collect(),
            None => about.to_vec(),
        };
        self.within(o, about, met)
    }

    fn within(&self, i: u32, mut about: Vec<Way>, met: &mut Met) -> bool {
        let Ends { sk, unsolved, none, every } = *self;
        let Some(SolidE { def, .. }) = sk.solids.get(i as usize) else { return false };
        // met again, and while it is being asked, what is made of itself, which has none of its own
        let key = (i, about.iter().map(|(n, held)| (n.map(f64::to_bits), *held)).collect());
        if let Some(&known) = met.get(&key) {
            return known;
        }
        met.insert(key.clone(), false);
        let ended = if none(i as usize) {
            matches!(def, SolidDef::Through { face } if unsolved.closes(&about, &section_ways(sk, *face)))
        } else if let Some((source, put)) = super::document::copied(def) {
            let back = put.pose(sk).ok().map(|p| p.inverse());
            let about: Vec<Way> = back.map_or(Vec::new(),
                |p| about.iter().map(|&(n, _)| (p.vector(n), false)).collect());
            self.read(source, i, &about, met)
        } else {
            match def {
                SolidDef::Body { stock, on, bound, .. } => {
                    let [on, ..] = super::faces::stratum(sk, i as usize, on.iter().copied(), []);
                    // (a member's own sides end no more of it for being the body's too, nor where a copy
                    // has put them round: what ends it there is what stands beside it)
                    let mut read = |m: u32| {
                        let mut about = about.clone();
                        for way in planes_beside(sk, i, Some(m)).iter().map(Side::way) {
                            if !about.contains(&way) { about.push(way); }
                        }
                        self.read(m, i, &about, met)
                    };
                    bound.iter().any(|&b| read(b)) || {
                        let mut of = std::iter::once(*stock).chain(on);
                        let mut one = |m| read(m);
                        if every { of.all(one) } else { of.any(&mut one) }
                    }
                }
                SolidDef::Region { terms, .. } => match terms.iter().map(whole).collect::<Option<Vec<_>>>() {
                    // a Boolean of solids named whole, not yet read as the body it is (`membership`)
                    Some(of) if !of.is_empty() => of.iter().filter(|(_, c)| *c == Cmp::Le)
                        .any(|&(s, _)| self.read(s, i, &about, met)),
                    _ if open(sk, terms) =>
                        unsolved == Unsolved::Ended && terms.iter().any(|t| t.stood(sk).is_err())
                            || {
                                about.extend(planes_of(sk, i).iter().map(Side::way));
                                unsolved.closes(&about, &[])
                            },
                    _ => true,
                },
                SolidDef::Empty => false,
                _ => true,
            }
        };
        met.insert(key, ended);
        ended
    }
}

/// Whether solid `i`, a body, has an end whatever it is cut from or kept with.
pub(super) fn ends_itself(sk: &Sketch, i: u32) -> bool {
    Ends { sk, unsolved: Unsolved::No, none: &|t| through(sk, t), every: true }.at(i, &[])
}

/// Which way a half-space faces, and whether that is held: the drawing's relations turn it no further,
/// and no copy or image carries it by what they may.
pub(super) type Way = (V, bool);

/// What `Ends` has answered, by the solid and the half-spaces about it.
type Met = BTreeMap<(u32, Vec<([u64; 3], bool)>), bool>;

/// A half-space, `n · x <= d`, and whether the way it faces is held (`Way`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Side { pub n: V, pub d: f64, pub held: bool }

impl Side {
    pub(super) fn way(&self) -> Way { (self.n, self.held) }

    /// It carried by `by`, a copy's placement or an image's.
    pub(super) fn moved(self, by: crate::envelope::Motion) -> Side {
        let n = by.vector(self.n);
        Side { n, d: self.d + crate::space::dot(n, by.point([0.0; 3])), held: false }
    }
}

/// The box `sides` leave, where they leave one (`polytope_box`).
pub(super) fn box_of(sides: &[Side]) -> Option<[[f64; 2]; 3]> {
    let planes: Vec<(V, f64)> = sides.iter().map(|s| (s.n, s.d)).collect();
    super::field::region::polytope_box(&planes)
}

/// Whether both axes of frame `f` are held: the ways it faces, wherever it stands.
fn turned_no_more(sk: &Sketch, f: usize) -> bool {
    sk.frames[f].chart.as_ref().is_none_or(|c|
        [c.u, c.v].iter().all(|&a| sk.direction_held(EntRef::axis(a as usize))))
}

/// The half-spaces about a plain set (`region::planes_about`).
fn sides_about(sk: &Sketch, t: &RegionTerm) -> Option<Vec<Side>> {
    let held = match t.shape {
        RegionShape::Cylinder { about } => sk.direction_held(about),
        RegionShape::Cone { axis } => sk.direction_held(EntRef::line(axis as usize)),
        RegionShape::Plane { along, .. } if along.kind == EntKind::Frame => turned_no_more(sk, along.i()),
        RegionShape::Plane { along, .. } => sk.direction_held(along),
        _ => true,
    };
    Some(super::region::planes_about(sk, t)?.into_iter().map(|(n, d)| Side { n, d, held }).collect())
}

/// **Whether half-spaces whose normals are `ways` leave no way out**: what they have in common, wherever
/// each stands, has an end (`polytope_box`).
fn close(ways: impl IntoIterator<Item = V>) -> bool {
    let sides: Vec<(V, f64)> = ways.into_iter().filter_map(crate::space::normalised).map(|n| (n, 1.0)).collect();
    super::field::region::polytope_box(&sides).is_some()
}

/// **The half-spaces solid `i` is known to lie within** (#1953): about a region's half-spaces, balls,
/// cylinders and cones, and those of everything a body is kept within, or stands on alone.  A prism
/// through everything's are the four about its section (#1968), so two that cross leave each other no way
/// out, and two that run one way are left the way they run.
pub(super) fn planes_of(sk: &Sketch, i: u32) -> Vec<Side> { planes_beside(sk, i, None) }

/// `planes_of`, but for what member `but` of body `i` gives it.
fn planes_beside(sk: &Sketch, i: u32, but: Option<u32>) -> Vec<Side> {
    fn into(sk: &Sketch, i: u32, but: Option<u32>, active: &mut Vec<u32>, out: &mut Vec<Side>) {
        let Some(s) = sk.solids.get(i as usize).filter(|_| !active.contains(&i)) else { return };
        active.push(i);
        let read = |o: u32, active: &mut Vec<u32>, out: &mut Vec<Side>| {
            let from = out.len();
            into(sk, o, None, active, out);
            if let Some(image) = super::document::read_by(sk, o, i) {
                for side in &mut out[from..] { *side = side.moved(image) }
            }
        };
        match &s.def {
            SolidDef::Region { terms, .. } =>
                out.extend(terms.iter().filter_map(|t| sides_about(sk, t)).flatten()),
            SolidDef::Body { stock, on, bound, .. } => {
                for &b in bound.iter().filter(|&&b| but != Some(b)) { read(b, active, out); }
                if on.is_empty() && but != Some(*stock) { read(*stock, active, out); }
            }
            SolidDef::Through { .. } => out.extend(planes_about_tool(sk, i as usize).unwrap_or_default()),
            def => if let Some((source, put)) = super::document::copied(def) {
                let from = out.len();
                read(source, active, out);
                match put.pose(sk) {
                    Ok(pose) => for side in &mut out[from..] { *side = side.moved(pose) },
                    Err(_) => out.truncate(from),
                }
            },
        }
        active.pop();
    }
    let mut out = Vec::new();
    into(sk, i, but, &mut Vec::new(), &mut out);
    out
}

/// The half-spaces about tool `i` itself: a prism through everything's four, about its section in its
/// plane; a region's (`planes_of`).  `None` for any other, a roll among them, which no plane
/// ends.
pub(super) fn planes_about_tool(sk: &Sketch, i: usize) -> Option<Vec<Side>> {
    match sk.solids[i].def {
        SolidDef::Through { face } => {
            let b = section_basis(sk, face);
            let held = section_held(sk, face);
            let spans = super::field::section_span(sk, face as usize, b.o, [b.u, b.v]).ok()?;
            // (a spline is read in chords, and may stand off them: each side goes out by as much)
            let off = super::field::section_slack(sk, face as usize);
            Some([b.u, b.v].into_iter().zip(spans).flat_map(|(w, [lo, hi])| {
                let (lo, hi) = (lo - off, hi + off);
                let at = crate::space::dot(w, b.o);
                [(w, at + hi), (w.map(|x| -x), -(at + lo))].map(|(n, d)| Side { n, d, held })
            }).collect())
        }
        SolidDef::Region { .. } => Some(planes_of(sk, i as u32)),
        _ => None,
    }
}

/// The ways the four of `planes_about_tool` face, for a section.
fn section_ways(sk: &Sketch, face: u32) -> [Way; 4] {
    let (b, held) = (section_basis(sk, face), section_held(sk, face));
    [b.u, b.v, b.u.map(|x| -x), b.v.map(|x| -x)].map(|w| (w, held))
}

/// Whether the plane face `face` is drawn in is turned no more.
fn section_held(sk: &Sketch, face: u32) -> bool {
    sk.faces.get(face as usize).and_then(|f| f.plane).is_none_or(|p| turned_no_more(sk, p as usize))
}

/// The plane face `face` is drawn in.
fn section_basis(sk: &Sketch, face: u32) -> crate::plane::Basis {
    match sk.faces.get(face as usize).and_then(|f| f.plane) {
        Some(p) => sk.basis(p as usize),
        None => crate::plane::Basis::page(),
    }
}

/// The box of a prism through everything's own section, where tool `i` is one.
pub(super) fn section_box(sk: &Sketch, i: usize) -> Option<[[f64; 2]; 3]> {
    let SolidDef::Through { face } = sk.solids[i].def else { return None };
    let n = section_basis(sk, face).normal();
    let at = crate::space::dot(n, section_basis(sk, face).o);
    let mut sides = planes_about_tool(sk, i)?;
    sides.extend([(n, at), (n.map(|x| -x), -at)].map(|(n, d)| Side { n, d, held: true }));
    box_of(&sides)
}

/// **Whether region solid `i` is ended by the bodies it is used on, and by nothing of its own** (#953,
/// #1870, #1923, #1968): a set of half-spaces (`kept_half`), or one of half-spaces, balls, cylinders and
/// cones, a cone grown or shrunk too (#1896; a ball's and a cylinder's offset is its radius moved), within
/// them or outside, that they do not close (`region::closes`) — a ring outside a cylinder, a rod of no
/// length, all that is outside a ball.  Cut from a body, kept in common with one, or material of a body so
/// used (`ended_elsewhere`), it is read with no end (`region::general`) and built over those bodies'
/// material (`bounded::kept`).  One its own terms close is the region it is, used as any solid is.
pub fn kept_endless(sk: &Sketch, i: usize) -> bool {
    let Some(SolidDef::Region { terms, .. }) = sk.solids.get(i).map(|s| &s.def) else {
        return false;
    };
    // (the terms' own closing, asked once, before who uses it, which is a scan of the drawing)
    let half = || !terms.is_empty() && terms.iter().all(|t| matches!(t.shape, RegionShape::Plane { .. }));
    let common = in_common(sk, i);
    common && half() || open(sk, terms) && (common || ended_elsewhere(sk, i))
}

/// **Whether region solid `i` is outside bodies and within nothing that ends it** (#1923): each
/// body it is outside of set aside, no term or ones that close no region, and no other body to end
/// it — `{ p | p not in tool; p distance(<= 5mm) std.z }` taken by itself or in union with a body.
pub(crate) fn only_outside(sk: &Sketch, i: usize) -> bool {
    let Some(SolidDef::Region { terms, .. }) = sk.solids.get(i).map(|s| &s.def) else {
        return false;
    };
    let rest: Vec<RegionTerm> = terms.iter()
        .filter(|t| !matches!(whole(t), Some((_, Cmp::Ge)))).cloned().collect();
    rest.len() < terms.len() && open(sk, &rest) && !in_common(sk, i) && !ended_elsewhere(sk, i)
}

/// Whether `terms` are half-spaces, balls, cylinders and cones that close no region; none of them, and
/// the region is all of space.
pub(super) fn open(sk: &Sketch, terms: &[RegionTerm]) -> bool {
    terms.iter().all(|t| match t.shape {
        RegionShape::Plane { .. } | RegionShape::Cone { .. } => true,
        RegionShape::Ball { .. } | RegionShape::Cylinder { .. } => t.grow.is_none(),
        _ => false,
    }) && !super::region::closes(sk, terms)
}

/// **A revolution**: a face's patch swept by a turn about a line in its plane, over an interval
/// of the roll one end of which is nothing — turned `sweep` from where it is drawn, the way the
/// interval runs (`sense: cw` for one below nothing).
fn revolution(Turned { face, axis, ends, .. }: Turned) -> Option<SolidDef> {
    use std::f64::consts::TAU;
    let (sweep, sense) = crate::model::turn_between(ends[0], ends[1])?;
    if sweep > TAU {
        return None;
    }
    let sweep = if sweep == TAU { Extent::whole() } else { Extent::at(sweep) };
    Some(SolidDef::Revolve { face, axis, sweep, sense })
}

/// A face turned about a line or an axis in its plane between two angles, wherever they are: the
/// angles from where it is drawn (radians, right-handed about the axis), and how far it turns a
/// radian of the roll its region's interval is stated in.
pub struct Turned {
    pub face: u32,
    pub axis: EntRef,
    pub ends: [f64; 2],
    pub ratio: f64,
}

/// **Region solid `i` as a turn that starts off its face** (#747, #162 F6): `Revolution(f, about:
/// ax, from: 10deg, to: 60deg)`, no sweep of the evaluator's, so it stays the region it is; read
/// here for the handles its two ends are sized by.  `None` for any other solid.
pub fn turned(sk: &Sketch, i: usize) -> Option<Turned> {
    match &sk.solids.get(i)?.def {
        SolidDef::Region { terms, .. } => turned_face(sk, terms),
        _ => None,
    }
}

fn turned_face(sk: &Sketch, terms: &[RegionTerm]) -> Option<Turned> {
    let [t] = terms else { return None };
    let RegionShape::Swept { motion, roll, face } = t.shape else { return None };
    if !held(t) {
        return None;
    }
    let (axis, a, d, ratio) = turn_of(sk, motion)?;
    let f = sk.faces.get(face as usize)?;
    let b = match f.plane { Some(p) => sk.basis(p as usize), None => crate::plane::Basis::page() };
    if !lies_in(&b, a, d) {
        return None;
    }
    // a line turned about lies in the face's own plane as drawn, as `about:` held it
    if axis.kind == EntKind::Line {
        let l = sk.lines.get(axis.i())?;
        if [l.p1, l.p2].iter().any(|&p| sk.plane_of(p as usize).map(|x| x as u32) != f.plane) {
            return None;
        }
    }
    Some(Turned { face, axis, ends: roll.map(|r| ratio * r), ratio })
}

/// **An ordinate along an axis square to the section's plane is one along its normal** (#310):
/// `std.origin distance(>= -52mm, along: std.y) p` beside `p`'s section on the front plane, whose
/// normal runs against y, bounds the same points as an ordinate of at most 52 along that normal —
/// so it is written as that one, and a set saying a prism by a world's axis is recognised as the
/// prism it is.  Only where nothing the two read can move: the axis, the point it is measured from
/// and the section's plane all held, and the number stated.  Any other stays as written, and
/// `None` where none is rewritten.
fn along_the_normal(sk: &Sketch, terms: &[RegionTerm]) -> Option<Vec<RegionTerm>> {
    let face = terms.iter().find_map(|t| match t.shape {
        RegionShape::Section { face } if t.cmp == Cmp::Le => Some(face),
        _ => None,
    })?;
    let (frame, origin) = face_plane(sk, face).filter(|&(f, _)| sk.plane_fixed(f))?;
    let mut out = terms.to_vec();
    let mut any = false;
    let (n, at) = (sk.basis(frame).normal(), sk.world_point(origin as usize));
    for t in &mut out {
        let RegionShape::Plane { along, from, sign } = t.shape else { continue };
        let from = from as usize;
        let held = sk.direction_held(along) && sk.point_held(from) && sk.points[from].chart.is_none()
            && sk.plane_of(from).is_none_or(|v| sk.plane_fixed(v));
        let (Some(v), Some(d), true) = (stated(t), t.shape.normal(sk), held) else { continue };
        let along_n = crate::space::dot(d, n);
        if (along_n.abs() - 1.0).abs() > 1e-12 {
            continue;
        }
        // where the ordinate is counted from, along the normal from the plane
        let c = crate::space::dot(crate::space::sub(sk.world_point(from), at), n);
        let (lo, hi, cmp) = if along_n * sign > 0.0 {
            (c + v, t.hi.map(|h| c + h), t.cmp)
        } else {
            match (t.cmp, t.hi) {
                (Cmp::In, Some(h)) => (c - h, Some(c - v), Cmp::In),
                (Cmp::Ge, _) => (c - v, None, Cmp::Le),
                (Cmp::Le, _) => (c - v, None, Cmp::Ge),
                (Cmp::In, None) => continue,
            }
        };
        t.lo.c = lo;
        t.hi = hi;
        t.cmp = cmp;
        t.shape = RegionShape::Plane { along: EntRef::frame(frame), from: origin, sign: 1.0 };
        any = true;
    }
    any.then_some(out)
}

/// **The rule's names written on a region's terms** (#765), for the region no entry here
/// recognises: a section's term, or a draft's lean's, named by its face's edge where the face is
/// one edge and no hole (a circle), and an ordinate along that face's plane `near` where it bounds
/// the points from above and `far` from below — so every reader of the region's faces (its paths,
/// the field, a meridian, the exact solid) names them as a prism's, as a countersink's cone is.
/// Called once the ordinates are along the planes (`program::solids::build`'s `face_planes`).
pub fn name_terms(sk: &Sketch, terms: &mut [RegionTerm]) {
    let face_of = |t: &RegionTerm| match &t.shape {
        RegionShape::Section { face } if t.cmp == Cmp::Le => Some(*face),
        RegionShape::Measured { of } => lean(of).map(|(f, _, _)| f),
        _ => None,
    };
    let planes: Vec<EntRef> = terms.iter().filter_map(face_of)
        .filter_map(|f| face_plane(sk, f).map(|(p, _)| EntRef::frame(p))).collect();
    for t in terms.iter_mut() {
        if let Some(f) = face_of(t).and_then(|f| sk.faces.get(f as usize)) {
            if let ([edge], true) = (f.edge_names.as_slice(), f.holes.is_empty()) {
                if !edge.is_empty() {
                    t.name = edge.clone();
                }
            }
        } else if let RegionShape::Plane { along, sign, .. } = t.shape {
            if t.cmp != Cmp::In && planes.contains(&along) {
                t.name = if (t.cmp == Cmp::Le) == (sign > 0.0) { "near" } else { "far" }.into();
            }
        }
    }
}

/// Whether a term holds where its shape is at most nothing, stated: the one way a set is applied to
/// a region's point (`p in sec at(…) t`).
pub(crate) fn held(t: &RegionTerm) -> bool {
    t.cmp == Cmp::Le && t.hi.is_none() && stated(t) == Some(0.0)
}

/// A stated number of a term, its `lo`, where nothing grows it.
fn stated(t: &RegionTerm) -> Option<f64> {
    (t.unmoved() && t.lo.free.is_none()).then_some(t.lo.c)
}

/// The face plane's frame and the frame's origin point, where the face is drawn in a plane.
pub fn face_plane(sk: &Sketch, face: u32) -> Option<(usize, u32)> {
    let p = sk.faces.get(face as usize)?.plane? as usize;
    let origin = sk.frames.get(p)?.chart.as_ref()?.origin;
    Some((p, origin))
}

/// **What the terms say, each a fact of the table's** (`solid::says`): a section, an ordinate
/// along its plane's normal from its origin, a draft's lean — over the face's own plane — and a
/// face turned.  `None` where a term says anything else, or a number that is not stated.
fn gathered(sk: &Sketch, terms: &[RegionTerm]) -> Option<Says<u32, f64, Turned>> {
    let mut says = Says::default();
    // the face an ordinate or a lean is over: the section's, or the lean's
    let face = terms.iter().find_map(|t| match &t.shape {
        RegionShape::Section { face } => Some(*face),
        RegionShape::Measured { of } => lean(of).map(|(f, ..)| f),
        _ => None,
    });
    for t in terms {
        match &t.shape {
            RegionShape::Section { face } if t.cmp == Cmp::Le && t.hi.is_none() => {
                (stated(t)? == 0.0).then_some(())?;
                says.within(*face)?;
            }
            RegionShape::Plane { along, from, sign } => {
                let face = face?;
                let (frame, origin) = face_plane(sk, face)?;
                if *along != EntRef::frame(frame) || *from != origin || *sign != 1.0 {
                    return None;
                }
                let v = stated(t)?;
                match t.cmp {
                    Cmp::Ge => says.between(face, Some(v), None)?,
                    Cmp::Le => says.between(face, None, Some(v))?,
                    Cmp::In => says.between(face, Some(v), Some(t.hi?))?,
                }
            }
            RegionShape::Measured { of } if t.cmp == Cmp::Ge => {
                let (f, k, plane) = lean(of)?;
                // the drawn plane a lean is measured from is the face's own
                if stated(t)? != 0.0 || plane != EntRef::frame(face_plane(sk, f)?.0) {
                    return None;
                }
                once(&mut says.lean, (f, k))?;
            }
            RegionShape::Swept { .. } => {
                once(&mut says.turn, turned_face(sk, std::slice::from_ref(t))?)?;
            }
            _ => return None,
        }
    }
    Some(says)
}

/// **The sweep of a face the terms say**: a prism between two ordinates along its section's normal
/// — drafted, its section at each ordinate its own moved in by the ordinate's size times the
/// draft's tangent — one through everything (#746), or a revolution.
fn swept(sk: &Sketch, terms: &[RegionTerm]) -> Option<SolidDef> {
    match gathered(sk, terms)?.shape()? {
        Shape::Through(face) => Some(SolidDef::Through { face }),
        Shape::Turn(t) => revolution(t),
        Shape::Prism { face, from, to, draft, sectioned } => {
            if sectioned && draft.is_some_and(|k| k < 0.0) {
                return None;
            }
            let draft = draft.and_then(|k| {
                // the angle as a draughtsman states it, to a billionth of a degree
                let degrees = (k.datan().to_degrees() * 1e9).round() / 1e9;
                (degrees != 0.0).then(|| Extent {
                    text: format!("{}deg", crate::vocab::num(degrees)),
                    value: degrees.to_radians(),
                })
            });
            (from < to).then(|| SolidDef::Prism { face, from: Extent::at(from), to: Extent::at(to),
                                                  draft })
        }
    }
}

/// **A draft's lean**, `distance(p, beyond) − distance(p, within) ≥ k · distance(p, P)` over
/// `beyond := { q | q outside sec }`, `within := { q | q inside sec }` and `sec`'s plane `P`: the
/// face and `k`, the draft's tangent — the signed distance into the section at least `k` times
/// the ordinate's size.  `None` for any other sum.
pub(crate) fn lean(of: &[(crate::model::Target, f64)]) -> Option<(u32, f64, EntRef)> {
    use crate::model::Target;
    let mut face = None;
    let (mut out, mut into, mut plane) = (None, None, None);
    for (t, c) in of {
        match t {
            Target::Set { terms, .. } => {
                let [s] = terms.as_slice() else { return None };
                let RegionShape::Section { face: f } = s.shape else { return None };
                if s.hi.is_some() || stated(s)? != 0.0 || face.replace(f).is_some_and(|g| g != f) {
                    return None;
                }
                let slot = match s.cmp { Cmp::Ge => &mut out, Cmp::Le => &mut into, Cmp::In => return None };
                if slot.replace(*c).is_some() {
                    return None;
                }
            }
            Target::Ent(e) if e.kind == EntKind::Frame => {
                if plane.replace((*e, *c)).is_some() {
                    return None;
                }
            }
            _ => return None,
        }
    }
    let (a, b, (e, c)) = (out?, into?, plane?);
    (a > 0.0 && b == -a).then(|| (face.expect("a set"), -c / a, e))
}

/// **A turn**: motion `m` as a rotation about a fixed line with no advance — the line it turns
/// about as an entity (a drawn line, or a frame's axis), a point of it and its unit direction in
/// space, and its ratio (radians turned a radian of the roll).  `None` for any other motion.
pub fn turn_of(sk: &Sketch, m: u32) -> Option<(EntRef, [f64; 3], [f64; 3], f64)> {
    use crate::model::MotionDef;
    let node = sk.motions.get(m as usize)?;
    match node.def {
        MotionDef::Rotation { axis, .. } => {
            let (ratio, advance) = node.rotation(sk).ok()?;
            let l = sk.lines.get(axis as usize)?;
            let (a, b) = (sk.world_point(l.p1 as usize), sk.world_point(l.p2 as usize));
            let d = crate::space::normalised(crate::space::sub(b, a))?;
            (advance == 0.0).then_some((EntRef::line(axis as usize), a, d, ratio))
        }
        MotionDef::Joint { axis, ratio, advance } => {
            let x = sk.axes.get(axis as usize)?;
            let a = x.a.map(|q| sk.params[q as usize].value);
            let d = crate::space::normalised(x.d.map(|q| sk.params[q as usize].value))?;
            (advance == 0.0).then_some((EntRef::new(EntKind::Axis, axis as usize), a, d, ratio))
        }
        _ => None,
    }
}

/// Whether the line through `a` along the unit `d` lies in the plane of `b`, to the solve's
/// acceptance at the plane's reach.
pub fn lies_in(b: &crate::plane::Basis, a: [f64; 3], d: [f64; 3]) -> bool {
    use crate::space::{dot, norm, sub};
    let n = b.normal();
    let reach = 1.0 + norm(sub(a, b.o));
    dot(n, d).abs() < 1e-9 && dot(n, sub(a, b.o)).abs() < 1e-9 * reach
}
