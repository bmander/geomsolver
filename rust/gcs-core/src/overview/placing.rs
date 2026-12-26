//! **The frames that only place parts** (#668): what a front end shows with the parts, and not
//! while they are closed (#679).
//!
//! A part stands in a frame — one the document declares, `Plate(…) in stand`, or the instance's
//! own, which a mate such as `seats` turns and moves — and the frame's axes, its origin and the
//! three standard planes its body draws in (`std.front`, #542) are drawn where it stands.  They
//! say where the part is, which the part's object says already.
//!
//! A frame does more than that where something outside every part stands in it or is made of what
//! it makes: a point or a line of the assembly's own, an instance that is no part.  That one is
//! layout, and is drawn.  A relation that measures along it (`distance(…, along: bot.u)`) stands
//! nothing in it, and does not count.  Read off the drawing, once per outline.

use crate::ir::PathStep;
use crate::model::{EntKind, EntRef, Sketch};
use crate::program::Elaborated;
use std::collections::{BTreeMap, BTreeSet};

type Path = Vec<PathStep>;

/// The frames that only place parts.
#[derive(Default)]
pub(super) struct Placing {
    /// Each entity such a frame makes to say where it stands, itself among them, to the frame.
    pub of: BTreeMap<EntRef, EntRef>,
    /// The frames each part stands in, by the part's path.
    pub stands: BTreeMap<Path, Vec<EntRef>>,
}

/// The frames of `sk` that only place parts, `made_of` the instances an object outside them is
/// made of (`outline::made_of`).
pub(super) fn placing(e: &Elaborated, sk: &Sketch, made_of: &BTreeSet<Path>) -> Placing {
    let path = |r: EntRef| e.map.of_entity.get(&r).map(|s| s.path.0.as_slice());
    let of = parts_of_frames(e, sk);
    if of.is_empty() {
        return Placing::default();
    }
    // a part is an instance that makes a solid, or one of `made_of` (`outline::mark_parts`)
    let mut parts = made_of.clone();
    for p in (0..sk.solids.len()).filter_map(|i| path(EntRef::solid(i))) {
        for k in (1..=p.len()).filter(|&k| matches!(p[k - 1], PathStep::Instance(_))) {
            parts.insert(p[..k].to_vec());
        }
    }
    // what each frame places: the parts, and the frames standing in it; or something else
    let mut placed: BTreeMap<EntRef, BTreeSet<Path>> = BTreeMap::new();
    let mut carries: BTreeSet<(EntRef, EntRef)> = BTreeSet::new();
    let mut layout: BTreeSet<EntRef> = BTreeSet::new();
    for (&r, site) in &e.map.of_entity {
        // a motion is no drawing: a joint's is made of its frame's axis
        if r.kind == EntKind::Motion {
            continue;
        }
        let own = of.get(&r);
        for f in read_by(sk, r, &of) {
            if own == Some(&f) {
                continue;
            }
            let from = path(f).unwrap_or_default();
            let at = &site.path.0;
            let part = (1..=at.len()).map(|k| &at[..k])
                .find(|p| parts.contains(*p) && !from.starts_with(p));
            match (part, own) {
                (Some(p), _) => {
                    placed.entry(f).or_default().insert(p.to_vec());
                }
                (None, Some(&g)) => {
                    carries.insert((f, g));
                }
                (None, None) => {
                    layout.insert(f);
                }
            }
        }
    }
    // a frame carrying one that is drawn is drawn, and one carrying none that places a part is
    // no part's
    loop {
        let more: Vec<EntRef> = carries.iter()
            .filter(|(f, g)| !layout.contains(f) && (layout.contains(g) || !placed.contains_key(g)))
            .map(|&(f, _)| f).collect();
        if more.is_empty() {
            break;
        }
        layout.extend(more);
    }
    placed.retain(|f, _| !layout.contains(f));
    let mut out = Placing { of, stands: BTreeMap::new() };
    out.of.retain(|_, f| placed.contains_key(f));
    for (f, parts) in placed {
        for p in parts {
            out.stands.entry(p).or_default().push(f);
        }
    }
    out
}

/// Every entity a spatial frame makes to say where it stands, to the frame: itself, its axes, its
/// origin, its joint's axis, and its standard datums (`std.FrameDatums`, made under its name) with
/// theirs.
fn parts_of_frames(e: &Elaborated, sk: &Sketch) -> BTreeMap<EntRef, EntRef> {
    let mut of = BTreeMap::new();
    let axis = |a: u32| EntRef::new(EntKind::Axis, a as usize);
    let mut frame_is = |made: EntRef, frame: EntRef| {
        of.entry(made).or_insert(frame);
        if made.kind != EntKind::Frame {
            return;
        }
        let f = &sk.frames[made.i()];
        let chart = f.chart.iter()
            .flat_map(|c| c.axes().map(axis).chain([EntRef::point(c.origin as usize)]));
        for r in chart.chain(f.joint.iter().map(|j| axis(j.axis))) {
            of.entry(r).or_insert(frame);
        }
    };
    let spatial = |f: EntRef| f.kind == EntKind::Frame && !sk.frames[f.i()].planar();
    // the frames first, so an axis a datum shares with its frame is the frame's
    for f in (0..sk.frames.len()).map(EntRef::frame).filter(|&f| spatial(f)) {
        frame_is(f, f);
    }
    for (key, made) in e.map.keys() {
        let of = crate::flatten::frame_datum(key).and_then(|(f, _)| e.map.ent_named(f));
        if let Some(f) = of.filter(|&f| spatial(f)) {
            frame_is(made, f);
        }
    }
    of
}

/// The frames of `of` that `r` stands in, or is made of something of.
fn read_by(sk: &Sketch, r: EntRef, of: &BTreeMap<EntRef, EntRef>) -> BTreeSet<EntRef> {
    let mut on: Vec<EntRef> = sk.children(r);
    on.extend(sk.rides.get(&r).into_iter().flatten().map(|&f| EntRef::frame(f as usize)));
    match r.kind {
        EntKind::Point => on.extend(sk.frame_drawn_in(r.i()).map(EntRef::frame)),
        EntKind::Frame => {
            on.extend(sk.frames[r.i()].rides.iter().map(|&f| EntRef::frame(f as usize)));
        }
        _ => {}
    }
    on.iter().filter_map(|x| of.get(x).copied()).collect()
}
