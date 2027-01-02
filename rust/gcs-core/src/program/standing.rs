//! **An instance nothing places stands where it stands alone** (#1983), whatever reads it.
//!
//! An instance whose datums, or whose ports, something outside it reads stands in a frame of its
//! own (`flatten::framed`), which a mate on them places.  Which read is a mate is not in the path
//! read: `pin seats(…) skeleton.far.at.origin` places the pin and only reads the skeleton.  So it
//! is asked here, of the drawing solved with each such frame free:
//!
//! 1. **no statement puts it anywhere**: none outside the instance puts it, or what it made, on
//!    anything else (`views::puts`, #1937: of `a coincident b`, `a`), and no `fix` holds it;
//! 2. **and nothing holds it where it is**: where the drawing solves, the frame may still move all
//!    six ways, whatever follows it, and the drawing solves with it where it would stand.  A
//!    statement that puts something held on it (`std.origin coincident cyl.std.origin`) places it
//!    all the same, and so does a point drawn too far from it for what is said of the two.
//!
//! One for which both hold stands in the frame around its call, as an instance nothing reads
//! does: the document is elaborated again with no frame made for it (`Walk::own_frame`), its
//! `b.std.D` the datums its body reads.  A drawing with no instance the first is true of pays
//! nothing for the second.  It is read where the drawing solves, and not off the count of its rows,
//! which says a part mated along two of its axes is held one way too many, and a part square to one
//! it can only turn about that it may turn.
//!
//! Where two that nothing places would each do, they both stand if what is put on both is on both
//! there (`meet`).  If it cannot be, as a part seated on two turned apart, which of them stands is
//! not said, and neither is held: each keeps its freedoms, and they are warned of
//! (`forked`, W126).
use super::{counted, mated, views, Code, Diag, Elaborated, Instanced, SourceMap};
use crate::constraints::Constraint;
use crate::diagnose;
use crate::model::{EntKind, EntRef, Sketch};
use std::collections::{BTreeMap, BTreeSet};

/// An instance that stands in a frame of its own, and no statement puts anywhere.
struct Loose<'a> {
    name: &'a str,
    frame: usize,
    /// The numbers the frame stands by.
    numbers: BTreeSet<u32>,
}

/// What of a document's instances nothing places.
#[derive(Default)]
pub(super) struct Read {
    /// The instances that stand, by absolute name.
    pub stand: BTreeSet<String>,
    /// Those of which each could and not all: the ones tied together, by name.
    forked: Vec<BTreeSet<String>>,
}

/// W126 for the instances nothing places where a statement is put on more than one of them, so
/// that they cannot all stand: said once of each such group, at the first of them by name.
pub(super) fn forked(read: &Read, map: &SourceMap, place: &super::refused::Placing) -> Vec<Diag> {
    read.forked.iter().filter_map(|group| {
        let first = map.ent_named(&crate::flatten::instance_frame(group.first()?))?;
        let names: Vec<String> = group.iter()
            .map(|n| format!("`{}`", crate::vocab::said_path(n).unwrap_or_else(|| n.clone())))
            .collect();
        let (last, rest) = names.split_last()?;
        let (span, stmt, message) = place.said(map.site_of(first), format!(
            "{} and {last} are each placed by nothing, and what is put on them cannot be on all of \
             them where they stand, so nothing says which of them stands still: hold one of them, \
             as by seating it on `std.origin`", rest.join(", ")));
        Some(Diag::new(Code::W126, span, stmt, message))
    }).collect()
}

/// The instances of `e` that stand in a frame of their own and that nothing places.
pub(super) fn read(e: &Elaborated) -> Read {
    let map = &e.map;
    let (mut loose, mut out) = (loose(&e.sketch, map), Read::default());
    if loose.is_empty() {
        return out;
    }
    // (where it does not solve, what holds what is not known)
    let (sk, true) = counted::solved(e) else { return out };
    // the outermost first: one in another that stands is asked once it does (`elaborate`), and one
    // in another that is placed, or left free, is asked beside it
    while !loose.is_empty() {
        let frames: BTreeSet<u32> = loose.iter().map(|l| l.frame as u32).collect();
        let (outer, inner): (Vec<_>, Vec<_>) = loose.into_iter()
            .partition(|l| !sk.frames[l.frame].rides.iter().any(|g| frames.contains(g)));
        let found = held([&e.sketch, &sk], map, outer);
        out.forked.extend(found.forked);
        if !found.stand.is_empty() {
            out.stand = found.stand;
            break;
        }
        loose = inner;
    }
    out
}

/// The instances with a frame of their own that no statement of the document puts anywhere.
fn loose<'a>(sk: &Sketch, map: &'a SourceMap) -> Vec<Loose<'a>> {
    let datums = mated::datums(sk);
    let mut out: Vec<Loose<'a>> = map.keys()
        .filter(|(_, e)| e.kind == EntKind::Frame)
        .filter_map(|(k, e)| Some((crate::flatten::frame_instance(k)?, e.i())))
        .filter_map(|(name, frame)| {
            let c = sk.frames[frame].chart.as_ref().filter(|c| c.square)?;
            let axes = [c.u, c.v].into_iter().flat_map(|a| sk.axes[a as usize].d);
            let free = c.o.into_iter().chain(axes).all(|q| !sk.params[q as usize].fixed);
            free.then(|| Loose { name, frame, numbers: mated::frame_params(sk, frame, &datums) })
        })
        .collect();
    if out.is_empty() {
        return out;
    }
    let keys = map.keys().fold(BTreeMap::<EntRef, Vec<&str>>::new(), |mut of, (k, e)| {
        of.entry(e).or_default().push(k);
        of
    });
    let (stand_for, threaded) = (views::stand_for(sk), views::threaded(sk));
    let instances = instances(map);
    let stated: Vec<&Constraint> = sk.constraints.iter()
        .filter(|c| c.acts() && !c.is_intrinsic() && !views::of_itself(c)).collect();
    out.retain(|l| {
        let part = Part { sk, keys: &keys, stand_for: &stand_for, name: l.name, frame: l.frame };
        let own = instances.get(l.name);
        !stated.iter().any(|c| {
            // what its own body says of it is its drawing
            let within = own.is_some_and(|i| map.site_of_constraint(c.id)
                .is_some_and(|s| i.contains(&s.path)));
            !within && part.put_by(c, &threaded)
        })
    });
    out
}

/// An instance read as what a statement may put somewhere.
struct Part<'s> {
    sk: &'s Sketch,
    keys: &'s BTreeMap<EntRef, Vec<&'s str>>,
    stand_for: &'s [EntRef],
    name: &'s str,
    frame: usize,
}

/// What moves where a thing is put somewhere.
#[derive(Clone, Copy, PartialEq)]
enum Moves {
    Part,
    Other,
    Nothing,
}

impl Part<'_> {
    /// Whether the instance made `e`, or its frame did: by the name it goes by.
    fn made(&self, e: EntRef) -> bool {
        self.keys.get(&e).is_some_and(|ks| ks.iter().any(|k| {
            k.strip_prefix(self.name).is_some_and(|rest| rest.starts_with(['.', '#']))
        }))
    }

    /// Whether frame `f` stands where the instance's does, or rides it.
    fn carries(&self, f: usize) -> bool {
        f == self.frame || self.made(EntRef::frame(f))
            || self.sk.frames[f].rides.contains(&(self.frame as u32))
            || matches!(self.sk.frames[f].chart.as_ref().map(|c| &c.place),
                        Some(crate::model::Place::Of(g)) if *g as usize == self.frame)
    }

    /// What moves where each thing `e` stands on is put somewhere: a point the drawing finds, that
    /// point; one held where it is drawn, what it is drawn in.
    fn moves(&self, e: EntRef, out: &mut Vec<Moves>) {
        if self.made(e) {
            return out.push(Moves::Part);
        }
        let free = |ps: &[u32]| match views::held(self.sk, ps) {
            true => Moves::Nothing,
            false => Moves::Other,
        };
        let of_frame = |f: usize| match (self.carries(f), self.sk.frames[f].chart.as_ref()) {
            (true, _) => Moves::Part,
            (false, Some(c)) => {
                let axes = [c.u, c.v].into_iter().flat_map(|a| self.sk.axes[a as usize].d);
                free(&c.o.into_iter().chain(axes).collect::<Vec<u32>>())
            }
            (false, None) => Moves::Nothing,
        };
        match e.kind {
            EntKind::Frame => out.push(of_frame(e.i())),
            EntKind::Axis => match self.stand_for[e.i()] {
                f if f.kind == EntKind::Frame => out.push(of_frame(f.i())),
                _ => out.push(free(&self.sk.axes[e.i()].d)),
            },
            EntKind::Point if !self.sk.point_held(e.i()) => out.push(Moves::Other),
            EntKind::Point => {
                out.push(views::frame_of(self.sk, e.i()).map_or(Moves::Nothing, of_frame))
            }
            _ => {
                let mut pts = Vec::new();
                views::points(self.sk, e, &mut pts, 0);
                pts.into_iter().for_each(|p| self.moves(EntRef::point(p), out));
            }
        }
    }

    /// Whether `c` puts the instance on something that is no part of it: of what the statement puts
    /// (`views::puts`, and an axis a point is raised along, which runs through what is on it), the
    /// instance is all that can move.
    fn put_by(&self, c: &Constraint, threaded: &BTreeMap<usize, bool>) -> bool {
        let all = c.entities();
        let of = |e: &EntRef| {
            let mut out = Vec::new();
            self.moves(*e, &mut out);
            out
        };
        if all.iter().all(|e| of(e).iter().all(|&m| m == Moves::Part)) {
            return false;
        }
        let through = c.axes_placed_by().find(|k| threaded.contains_key(k))
            .map(|k| EntRef::new(EntKind::Axis, k));
        let put = match through {
            Some(k) => Some(k),
            None => all.get(views::puts(c)).copied(),
        };
        put.is_some_and(|e| {
            let moves = of(&e);
            moves.contains(&Moves::Part) && !moves.contains(&Moves::Other)
        })
    }
}

/// Of `loose`, none of which stands in another, those that stand: with each held, nothing else
/// loses a freedom where the drawing solves, `sk`.  But they stand where they are drawn and not
/// where the solve brought them, so the drawing is asked there too, those tied together at once
/// (`meet`): from its seeds `start`, where what nothing places is, or from where it solved.  One
/// that does not do, by itself, is held elsewhere by what reads it, and keeps its freedoms.
fn held([start, sk]: [&Sketch; 2], map: &SourceMap, loose: Vec<Loose<'_>>) -> Read {
    let around: Vec<Option<usize>> = loose.iter().map(|l| views::around(sk, l.frame)).collect();
    let free = free(sk, map, &around, &loose);
    let tied: Vec<Vec<usize>> = tied(sk, &loose).into_iter()
        .map(|tied| tied.intersection(&free).copied().collect::<Vec<usize>>())
        .filter(|tied| !tied.is_empty()).collect();
    let (mut stand, mut forked) = (Vec::new(), Vec::new());
    // no group has to do with another, so they are asked all at once, and by halves only where
    // that does not do: a solve for each was the square of the drawing (#1986)
    let mut asked = vec![&tied[..]];
    while let Some(groups) = asked.pop().filter(|groups| !groups.is_empty()) {
        let these = groups.concat();
        if [start, sk].into_iter().any(|sk| meet(sk, &around, &loose, &these)) {
            stand.extend(these);
        } else if groups.len() > 1 {
            let (first, rest) = groups.split_at(groups.len() / 2);
            asked.extend([rest, first]);
        } else if these.len() > 1 {
            forked.push(these);
        }
    }
    let name = |k: &usize| loose[*k].name.to_string();
    Read {
        stand: stand.iter().map(name).collect(),
        forked: forked.iter().map(|ks| ks.iter().map(name).collect()).collect(),
    }
}

/// Those of `loose`, each in the frame `around` it, that held cost the drawing their own six
/// freedoms and no other's.  In a frame that moves, a part that stands is carried by it, so what is
/// drawn there is asked with that frame held too, of an instance's own statements alone where it is
/// an instance's.
fn free(
    sk: &Sketch, map: &SourceMap, around: &[Option<usize>], loose: &[Loose<'_>],
) -> BTreeSet<usize> {
    let all_six = |sk: &mut Sketch, these: Vec<usize>| -> Vec<usize> {
        let numbers: Vec<&BTreeSet<u32>> = these.iter().map(|&k| &loose[k].numbers).collect();
        let ways = diagnose::ways(sk, &numbers);
        these.into_iter().zip(ways).filter(|&(_, n)| n == 6).map(|(k, _)| k).collect()
    };
    let mut groups: BTreeMap<Option<usize>, Vec<usize>> = BTreeMap::new();
    for k in all_six(&mut sk.clone(), (0..loose.len()).collect()) {
        groups.entry(around[k]).or_default().push(k);
    }
    let datums = mated::datums(sk);
    let instances = instances(map);
    let owners: BTreeMap<usize, &str> = map.keys().filter(|(_, e)| e.kind == EntKind::Frame)
        .filter_map(|(k, e)| Some((e.i(), crate::flatten::frame_instance(k)?))).collect();
    groups.into_iter().flat_map(|(around, group)| {
        let Some(f) = around.filter(|&f| !sk.plane_fixed(f)) else { return group };
        let mut inside = sk.clone();
        hold(&mut inside, &mated::frame_params(sk, f, &datums));
        if let Some(owner) = owners.get(&f).and_then(|n| instances.get(n)) {
            inside.constraints.retain(|c| {
                map.site_of_constraint(c.id).is_none_or(|s| owner.contains(&s.path))
            });
        }
        all_six(&mut inside, group)
    }).collect()
}

/// The document's instances by absolute name.
fn instances(map: &SourceMap) -> BTreeMap<&str, &Instanced> {
    map.instances.iter().filter_map(|i| Some((i.prefix.strip_suffix('.')?, i))).collect()
}

/// Whether what is put on those of `loose` at `these` is on all of them where they stand: the
/// drawing solves with each held where the frame `around` it, or the world, is.
fn meet(
    sk: &Sketch, around: &[Option<usize>], loose: &[Loose<'_>], these: &[usize],
) -> bool {
    let (mut sk, datums) = (sk.clone(), mated::datums(sk));
    for &k in these {
        let (o, u, v) = match around[k] {
            Some(f) => {
                let numbers = mated::frame_params(&sk, f, &datums);
                hold(&mut sk, &numbers);
                let b = sk.basis(f);
                (b.o, b.u, b.v)
            }
            None => ([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
        };
        let Some(c) = sk.frames[loose[k].frame].chart.clone() else { return false };
        let (x, y) = (sk.axes[c.u as usize].d, sk.axes[c.v as usize].d);
        for (q, at) in c.o.into_iter().chain(x).chain(y).zip(o.into_iter().chain(u).chain(v)) {
            sk.params[q as usize].value = at;
            sk.params[q as usize].fixed = true;
        }
    }
    crate::solve::solve(&mut sk, crate::solve::SolveOpts::default()).settled()
}

/// `group` by what ties them together besides themselves: those one part of the drawing reads with
/// every one of them held, and those another reads with one of these.
fn tied(sk: &Sketch, group: &[Loose<'_>]) -> Vec<BTreeSet<usize>> {
    let mut whose: BTreeMap<u32, BTreeSet<usize>> = BTreeMap::new();
    for (k, l) in group.iter().enumerate() {
        l.numbers.iter().for_each(|&q| { whose.entry(q).or_default().insert(k); });
    }
    let derived = sk.derived_from();
    let reads: BTreeMap<u32, BTreeSet<usize>> = sk.constraints.iter().map(|c| {
        let of = c.params(sk).into_iter()
            .flat_map(|q| derived.get(&q).into_iter().flatten().copied().chain([q]));
        (c.id, of.filter_map(|q| whose.get(&q)).flatten().copied().collect())
    }).collect();
    let mut still = sk.clone();
    group.iter().for_each(|l| hold(&mut still, &l.numbers));
    let parts = diagnose::tied(&still).into_iter()
        .map(|part| part.iter().filter_map(|c| reads.get(c)).flatten().copied().collect());
    let each = (0..group.len()).map(|k| BTreeSet::from([k]));
    let sets: Vec<BTreeSet<usize>> = each.chain(parts).chain(reads.values().cloned()).collect();
    let mut out: Vec<BTreeSet<usize>> =
        views::joined(&sets).into_iter().map(|(tied, _)| tied).collect();
    out.sort();
    out
}

fn hold(sk: &mut Sketch, numbers: &BTreeSet<u32>) {
    for &q in numbers {
        sk.params[q as usize].fixed = true;
    }
}
