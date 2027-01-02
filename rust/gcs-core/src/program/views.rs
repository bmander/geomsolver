//! What a solve says about planes that elaboration could not: two planes of a projection that
//! came out parallel, two lines meant to have a common perpendicular that came out parallel
//! (E065), and two planes that lie on one another (W113, `docs/planes-plan.md`).

#[allow(unused_imports)]
use crate::fmath::Det;
use super::{Code, Diag, SourceMap};
use crate::constraints::{CKind, Constraint, SpecKind};
use crate::model::{EntKind, EntRef, Excerpt, Excerpts, Origin, Owner, Sketch};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write;

/// Whether every one of `ps` is held.
pub(super) fn held(sk: &Sketch, ps: &[u32]) -> bool {
    ps.iter().all(|&q| sk.params[q as usize].fixed)
}

/// A plane this close to another, in turn and in where it stands, lies on it.
pub(super) const ON_PLANE: f64 = 1e-9;

/// E065 for every statement a solve left degenerate: a projection whose two planes came out
/// parallel, a skew distance whose two lines did.
pub(crate) fn degenerate(sk: &Sketch, map: &SourceMap) -> Vec<Diag> {
    let mut out = Vec::new();
    for c in &sk.constraints {
        let message = match c.kind {
            CKind::ProjectSolved => {
                let (a, b) = (c.args[2].ent().i(), c.args[3].ent().i());
                let (na, nb) = (sk.basis(a).normal(), sk.basis(b).normal());
                let parallel =
                    crate::space::norm(crate::space::cross(na, nb)) <= crate::plane::PARALLEL_TOL;
                // a point drawn in two planes the solve turned parallel: said where the point is
                // declared, as it is of two planes placed parallel before the solve (§6.7)
                let (p, t) = (c.args[0].ent().i(), c.args[1].ent().i());
                let fold = crate::model::Owner::Twin(p as u32, t as u32);
                let fold = crate::model::Origin::Intrinsic(fold);
                if parallel && c.origin == fold {
                    out.extend(super::planes::twin_parallel(sk, map, p, a, b));
                    continue;
                }
                parallel.then(|| format!(
                        "`{}` and `{}` came out parallel, so no fold line relates them and the \
                         projection says nothing",
                        sk.plane_name(a), sk.plane_name(b)
                    ))
            }
            CKind::LineLine3 => {
                let dir = |i: usize| {
                    let l = &sk.lines[c.args[i].ent().i()];
                    crate::space::sub(sk.lifted(l.p2 as usize), sk.lifted(l.p1 as usize))
                };
                let (a, b) = (dir(0), dir(1));
                let m = crate::space::norm(crate::space::cross(a, b));
                (m <= crate::plane::PARALLEL_TOL * crate::space::norm(a) * crate::space::norm(b))
                    .then(|| "the two lines came out parallel in space, and parallel lines have \
                              no common perpendicular to measure"
                        .to_string())
            }
            _ => None,
        };
        if let Some(message) = message {
            let site = map.site_of_constraint(c.id);
            out.push(Diag::new(
                Code::E065,
                site.map(|s| s.span).unwrap_or_default(),
                site.map(|s| s.stmt),
                message,
            ));
        }
    }
    out
}

/// **A plane's axes pass through its origin** (#84), and where its axes are held, so is that: two
/// held axes hold the origin where they meet, and a plane held where its held axes are not is
/// refused.  E067 for axes that do not meet (or run alike), and for a plane standing off one.
/// Held numbers make no equation (`System`'s intrinsic rule), so this is said here or nowhere.
pub(crate) fn origins_on_axes(sk: &mut Sketch, map: &SourceMap) -> Vec<Diag> {
    use crate::space::{add, cross, dot, lerp, norm, normalised, scale, sub};
    let line = |sk: &Sketch, r: usize| {
        let ax = &sk.axes[r];
        let whole = held(sk, &ax.d) && held(sk, &ax.a);
        let d = normalised(ax.d.map(|q| sk.params[q as usize].value));
        (whole, ax.a.map(|q| sk.params[q as usize].value), d)
    };
    let tol = ON_PLANE * sk.extent().max(1.0);
    let mut out = Vec::new();
    for p in sk.charted() {
        let pl = &sk.frames[p];
        let (o, sides) = (pl.o, [(pl.u as usize, "u"), (pl.v as usize, "v")]);
        let lines = sides.map(|(r, _)| line(sk, r));
        let [(hu, au, du), (hv, av, dv)] = lines;
        let mut refuse = |message: String| {
            let site = map.site_of(EntRef::frame(p));
            out.push(Diag::new(Code::E067, site.map(|s| s.span).unwrap_or_default(),
                            site.map(|s| s.stmt), message));
        };
        let name = sk.plane_name(p);
        if held(sk, &o) {
            let at = o.map(|q| sk.params[q as usize].value);
            for ((h, a, d), (_, k)) in lines.into_iter().zip(sides) {
                let (true, Some(d)) = (h, d) else { continue };
                if norm(cross(sub(at, a), d)) > tol {
                    refuse(format!(
                        "`{name}` is held where its axis `{name}.{k}` is not, and a plane's axes \
                         pass through its origin: a plane parallel to another says so with \
                         `parallel` (`{name}.{k} parallel ….{k}`)"
                    ));
                }
            }
            continue;
        }
        let (true, true, Some(du), Some(dv)) = (hu, hv, du, dv) else { continue };
        // the two lines' nearest points: a + s·d for each
        let n = cross(du, dv);
        if norm(n) <= crate::plane::PARALLEL_TOL {
            refuse(format!("the axes of `{name}` run alike, and a plane needs two directions"));
            continue;
        }
        let w = sub(av, au);
        let nn = dot(n, n);
        let s = dot(cross(w, dv), n) / nn;
        let t = dot(cross(w, du), n) / nn;
        let (pu, pv) = (add(au, scale(du, s)), add(av, scale(dv, t)));
        if norm(sub(pu, pv)) > tol {
            refuse(format!(
                "the axes of `{name}` do not meet, and a plane's axes pass through its origin"
            ));
            continue;
        }
        let at = lerp(pu, pv, 0.5);
        for k in 0..3 {
            let q = &mut sk.params[o[k] as usize];
            q.value = at[k];
            q.fixed = true;
        }
    }
    out
}

/// **An instance's own frame starts where the frame around its call stands** (#548): each
/// instance read as a frame (`flatten::frame_instance`), in build order so one nested in another
/// reads it seeded, along the innermost frame with axes that it rides — a mate outside then
/// starts from the pose its call puts it in, and a frame no `in` encloses starts as the world.
pub(crate) fn instance_frames(sk: &mut Sketch, res: &super::resolve::Resolver) {
    let owned = |key: &str, e: &EntRef| {
        e.kind == EntKind::Frame && crate::flatten::frame_instance(key).is_some()
    };
    let mut own: Vec<usize> =
        res.of.iter().filter(|(key, e)| owned(key, e)).map(|(_, e)| e.i()).collect();
    own.sort_unstable();
    for f in own {
        if let Some(g) = around(sk, f) {
            sk.seed_at_frame(f, g);
        }
    }
}

/// The innermost frame with axes that frame `f` rides: where an instance's own frame starts, and
/// where it stands if nothing places it (`standing`).
pub(super) fn around(sk: &Sketch, f: usize) -> Option<usize> {
    sk.frames[f].rides.iter().rev().map(|&g| g as usize).find(|&g| sk.frames[g].chart.is_some())
}

/// Each plane's axes stood through its origin again, the first plane over an axis taking it, as
/// the plane's build stood them (`Sketch::push_plane`) — once `fix` has said where the planes
/// stand and which way their axes run, so a plane held off the world origin carries its axes
/// with it and needs no `hint` saying where it is.  An axis whose place a `fix` holds stays.
pub(crate) fn stand_axes(sk: &mut Sketch) {
    let mut stood = vec![false; sk.axes.len()];
    let placed = sk.placed_axes();
    for p in sk.charted() {
        let pl = &sk.frames[p];
        let o = pl.o.map(|q| sk.params[q as usize].value);
        for r in [pl.u as usize, pl.v as usize] {
            let free = placed[r] && !sk.axes[r].a.iter().any(|&q| sk.params[q as usize].fixed);
            if free && !std::mem::replace(&mut stood[r], true) {
                sk.stand_axis_through(r, o);
            }
        }
    }
}

/// The planes that lie on one another, two by two, with the relations reading points drawn in both.
pub(crate) fn lying(sk: &Sketch) -> std::collections::BTreeMap<(usize, usize), Vec<&Constraint>> {
    // the planes each relation reads drawn points of — a plane's own origin is where the plane
    // stands, not drawing in it
    let mut pairs: BTreeMap<(usize, usize), Vec<&Constraint>> = BTreeMap::new();
    for c in sk.constraints.iter().filter(|c| c.acts() && !c.is_intrinsic()) {
        let planes: BTreeSet<usize> =
            c.entities().into_iter().flat_map(|e| drawn_in(sk, e)).collect();
        for &i in &planes {
            for &j in planes.range(i + 1..) {
                pairs.entry((i, j)).or_default().push(c);
            }
        }
    }
    let tol = ON_PLANE * sk.extent().max(1.0);
    pairs.retain(|&(i, j), _| sk.basis(i).coplanar(&sk.basis(j), tol));
    pairs
}

/// W113 for two planes that lie on one another — turned alike up to a turn in themselves and
/// standing in one place — where a relation reads points drawn in each: one plane in space, read
/// twice, and the relation is read in space where the plane would do.  Permitted (a part's plane
/// turned within the front is the common case, and two parts drawn on one plane relate nothing),
/// and said once, at the later plane's declaration — where the document holds it (`Placing`,
/// #904 A13): a plane a definition of a module declares at the instance that drew it, and a
/// frame's own datum (`std.front` read in an instance's body) at its frame's, named as the
/// document reads it (`crank.std.front`), never inside `std`.  A relation that places an
/// instance (`Seats`) is none: a mate is read in space however its planes come out, and has no
/// form in the plane to write instead (#1374).  Nor is a point carried by a motion (`a coincident b
/// at(under: g) τ`): it is turned in space whatever `τ` comes to, `0deg` among them (#1552).
pub(crate) fn coplanar(sk: &Sketch, map: &SourceMap, place: &super::refused::Placing)
    -> Vec<Diag> {
    let pairs = lying(sk);
    if pairs.is_empty() {
        return Vec::new();
    }
    let mut out = Vec::new();
    let mut said: BTreeSet<usize> = BTreeSet::new();
    let seats = Seats::read(sk, map);
    let across = pairs.into_iter()
        .filter(|(_, by)| by.iter()
            .any(|c| !seats.placed_by(c) && c.motion_reading().is_none()))
        .map(|(pair, _)| pair);
    // each frame's own datum (#542), by the frame it is of and its name in `FrameDatums`
    let datums: BTreeMap<usize, (usize, &str)> = map.keys()
        .filter(|(_, e)| e.kind == EntKind::Frame)
        .filter_map(|(k, e)| {
            let (frame, datum) = crate::flatten::frame_datum(k)?;
            let f = map.ent_named(frame).filter(|f| f.kind == EntKind::Frame)?;
            Some((e.i(), (f.i(), datum)))
        })
        .collect();
    let called = |p: usize| match (map.name_of(EntRef::frame(p)), datums.get(&p)) {
        (Some(n), _) => n.clone(),
        (None, Some(&(f, d))) => format!("{}.std.{d}", sk.plane_name(f)),
        (None, None) => sk.plane_name(p),
    };
    for (i, j) in across {
        if !said.insert(j) {
            continue;
        }
        // a frame's own datum is declared with its frame, which the document declares
        let at = datums.get(&j).map_or(j, |&(f, _)| f);
        let site = map.site_of(EntRef::frame(at)).or_else(|| map.site_of(EntRef::frame(j)));
        let (span, stmt, message) = place.said(site, format!(
            "`{}` lies on `{}`, and a relation reads points drawn in each: one plane in space, \
             so the relation is read in space where one plane would read it on the plane",
            called(j),
            called(i)
        ));
        let Some(stmt) = stmt else { continue };
        out.push(Diag::within(Code::W113, span, stmt, message));
    }
    out
}

/// The planes the points entity `e` stands on are drawn in, a plane's own origin apart.
fn drawn_in(sk: &Sketch, e: EntRef) -> BTreeSet<usize> {
    let mut pts = Vec::new();
    points(sk, e, &mut pts, 0);
    pts.into_iter().filter(|&p| sk.plane_of_origin(p).is_none())
        .filter_map(|p| sk.plane_of(p)).collect()
}

/// **What an instance's own frame is mated by** (#1374): the `std.origin` of each instance read
/// as a frame (`Chart::square`) and its axes, by the frame each is of.  Told by what they are,
/// never by the word a mate is said with, so `seats` and its three relations written out are read
/// alike.
struct Seats<'a> {
    sk: &'a Sketch,
    of: std::collections::BTreeMap<EntRef, usize>,
}

impl<'a> Seats<'a> {
    fn read(sk: &'a Sketch, map: &SourceMap) -> Seats<'a> {
        let mut of = std::collections::BTreeMap::new();
        let square = |p: usize| Some(stands_at(sk, p)).filter(|&f| sk.frames[f].square);
        for p in sk.charted() {
            let (Some(f), pl) = (square(p), &sk.frames[p]) else { continue };
            for a in [Some(pl.u), Some(pl.v), pl.normal].into_iter().flatten() {
                of.insert(EntRef::new(EntKind::Axis, a as usize), f);
            }
        }
        for (k, e) in map.keys().filter(|(_, e)| e.kind == EntKind::Point) {
            let origin = crate::flatten::frame_datum(k).is_some_and(|(_, d)| d == "origin");
            if let Some(f) = sk.plane_of(e.i()).filter(|_| origin).and_then(square) {
                of.insert(e, f);
            }
        }
        Seats { sk, of }
    }

    /// Whether `c` places an instance: one of the two things it relates is the instance's own
    /// `std.origin` or axis, and the other is drawn outside the instance.  A line or a circle
    /// drawn over `std.origin` is the instance's drawing, not its frame.
    fn placed_by(&self, c: &Constraint) -> bool {
        let of = c.entities();
        let [a, b, ..] = of[..] else { return false };
        let places = |datum: EntRef, other: EntRef| self.of.get(&datum).is_some_and(|&f| {
            self.of.get(&other) != Some(&f)
                && drawn_in(self.sk, other).into_iter().all(|p| !self.carried(p, f))
        });
        places(a, b) || places(b, a)
    }

    /// Whether plane `p` is frame `f`'s: a datum of it, or declared in what stands in it.
    fn carried(&self, p: usize, f: usize) -> bool {
        let g = stands_at(self.sk, p);
        g == f || self.sk.frames[g].rides.contains(&(f as u32))
    }
}

/// The frame plane `p` is a datum of (#542), or itself where it stands at a place of its own.
fn stands_at(sk: &Sketch, p: usize) -> usize {
    match sk.frames[p].place {
        crate::model::Place::Of(f) => f as usize,
        crate::model::Place::Own => p,
    }
}

/// The points an entity stands on, its axes and planes apart.
pub(super) fn points(sk: &Sketch, e: EntRef, out: &mut Vec<usize>, depth: u32) {
    match e.kind {
        EntKind::Point => out.push(e.i()),
        EntKind::Frame | EntKind::Axis => {}
        _ if depth < 4 => {
            for k in sk.children(e) {
                points(sk, k, out, depth + 1);
            }
        }
        _ => {}
    }
}

/// **The size of the whole drawing** (#1976), over every point the document says a start of:
/// `unseeded` are those that start by their place among the points, which the order chooses.
fn size(sk: &Sketch, unseeded: &BTreeSet<usize>) -> f64 {
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for p in (0..sk.points.len()).filter(|p| !unseeded.contains(p)) {
        let (x, y) = sk.point_xy(p);
        for (k, v) in [x, y].into_iter().enumerate() {
            (lo[k], hi[k]) = (lo[k].min(v), hi[k].max(v));
        }
    }
    (hi[0] - lo[0]).max(hi[1] - lo[1]).max(1.0)
}

/// **Where the planes stand, before the drawing is solved** (`docs/planes-plan.md`): a seed
/// that reads a place in another plane is read through that plane's pose, and a plane whose
/// axes or place the document solves for starts where its seeds put it — a fold line at the
/// world origin, say, when it stands on a line a hundred millimetres off.  So the statements
/// that say where the planes are — about axes and planes themselves, and about points of planes
/// already placed — are solved first, alone, round by round: a statement is taken once every
/// point it reads stands in a placed plane (or is held), and an axis or a plane is placed once
/// the statements taken determine it.  A point held in a frame — a plane's origin, or the
/// `std.origin` of the frame an instance stands in, held at its front's `(0, 0)` — is the frame's
/// own and stands for it, so a mate on an instance's datums (`seats`) places its frame here, its
/// place as well as its turn, and a part seated in a seated part once that part stands (#764).
/// What is said of one thing alone is solved before what ties two together (#1910): a part's seat
/// before the plane its body holds along its own lines, which follows it — together, a search a
/// half turn from the seat may stop part of the way, or not, by the order of its rows.
/// Of things tied only to one another, the one put on no other stands, and the rest come to it
/// (#1937, `stood`); and a point placed from one, which the document nowhere holds, is put on it
/// in its turn, and stands before what is put on the point (#1955, `Stations`).  `unseeded`: the
/// points the document says no start of.
/// The drawing in a plane never places it: its seeds are what is to be read through it.  Where the
/// drawing says where a plane stands (its origin on a point in space the solve finds), a statement
/// between it and another unplaced waits until it is placed: solved here, each would go part of the
/// way to the other's seed and lean to it, and the solve would carry the lean on (#1423).  Nothing
/// else moves; the hidden points are put back where their points now stand.  What nothing
/// places keeps its seed.
///
/// Which planes stand turned as the statements say, and not merely as they were seeded: each
/// plane both of whose axes are held or placed here.
pub(crate) fn place(sk: &mut Sketch, memo: &PlaceMemo, unseeded: &BTreeSet<usize>) -> Vec<bool> {
    // where every axis and plane is held already there is nothing to place, and nothing to
    // remember: `held` reads what is fixed, which placing never changes
    if Placed::held(sk, unseeded).all() {
        return place_planes(sk, memo, unseeded).0;
    }
    // what was placed from these very statements and seeds before — an earlier pass of
    // `elaborate`, or this pass with nothing moved since — is placed as it was then
    let key = fingerprint(sk, unseeded);
    if let Some(done) = memo.done.borrow().iter().find(|d| d.key == key) {
        for &(q, v) in &done.moved {
            sk.params[q].value = v;
        }
        memo.even.borrow_mut().extend(&done.even);
        return done.placed.clone();
    }
    let before: Vec<u64> = sk.params.iter().map(|p| p.value.to_bits()).collect();
    SOLVED.with(|n| n.set(PartsSolved { placings: n.get().placings + 1, ..n.get() }));
    // a stage of its own (#851): a round's solve and its diagnosis are of everything it places
    let planes = sk.frames.len();
    let placing = || crate::progress::Work::place(planes);
    let (placed, even) = crate::progress::during(placing, || place_planes(sk, memo, unseeded));
    let moved = sk.params.iter().enumerate()
        .filter(|(q, p)| p.value.to_bits() != before[*q])
        .map(|(q, p)| (q, p.value))
        .collect();
    memo.even.borrow_mut().extend(&even);
    memo.done.borrow_mut().push(Placing { key, moved, placed: placed.clone(), even });
    placed
}

/// **The planes placed once for each input** — one `elaborate`'s passes, each a fresh drawing
/// of the same document, place its planes again from the same statements and seeds, as do the
/// rounds of one pass where a reading moved nothing; `place` reads only the sketch and writes
/// only its numbers, so what it placed from one input is what it places from it again: each
/// input's numbers moved and its planes placed, by the input's fingerprint.
#[derive(Default)]
pub(crate) struct PlaceMemo {
    done: std::cell::RefCell<Vec<Placing>>,
    /// By the hash of the part and its numbers (`of_part`), each with how wide the drawing was.
    parts: std::cell::RefCell<BTreeMap<[u64; 2], Vec<(f64, Solved)>>>,
    /// Where each that held came to rest, by the hash of the part and which its numbers are.
    rests: std::cell::RefCell<BTreeMap<[u64; 2], Vec<Rest>>>,
    /// The frames of the pass in hand that were turned one of several ways as near (`unsaid`).
    even: std::cell::RefCell<BTreeSet<usize>>,
}

/// Where a part that held came to rest: its numbers, each with what one of it was worth
/// (`Param::scale`), those left free to move, and how wide the drawing was.
struct Rest {
    values: Vec<(f64, f64)>,
    moves: BTreeSet<u32>,
    wide: f64,
}

/// What an independent part of the statements came to (`PlaceMemo::solved`): the numbers it
/// moved, those left free to move, and whether its rows hold.
#[derive(Clone)]
struct Solved {
    values: Vec<(u32, f64)>,
    moves: BTreeSet<u32>,
    holds: bool,
}

/// Which of the whole drawing's each number of the drawing in hand is, where that is a scene of it.
#[derive(Clone, Default)]
struct There(Option<Vec<u32>>);

impl There {
    /// (one the scene alone has is none of the drawing's)
    fn number(&self, q: u32) -> u32 {
        self.0.as_ref().map_or(q, |of| of.get(q as usize).copied().unwrap_or(u32::MAX))
    }

    /// The same of an excerpt of the drawing in hand.
    fn of(&self, cut: &Excerpt) -> There {
        There(Some(cut.params.iter().map(|&q| self.number(q)).collect()))
    }
}

impl PlaceMemo {
    /// Another pass begun: its frames are its own.
    pub(super) fn pass(&self) {
        self.even.borrow_mut().clear();
    }

    /// **A part solved once for each input** (#1986): what an independent part of the statements
    /// comes to is settled by its own rows and what they read, which an excerpt is the whole of,
    /// so one solved before — in an earlier pass, or an earlier round of this one, since when
    /// only other planes' statements or seeds have changed — is what it was then.  **And one that
    /// starts where it came to rest stays there**: a drawing placed again starts from where it was
    /// placed, and two poses nearer than `solve::XTOL` are one to a solve.  How wide the drawing
    /// is the other planes change too, and a solve is judged by it: what held is kept in a drawing
    /// as near in size as a solve is not judged again in (`solve::RESIZE`), and so is what weighs its
    /// directions by that size (`solve_apart`), which one that takes no step does not read.  By
    /// the numbers `alone` is an excerpt of, `there` what those are in the whole drawing.
    fn solved(&self, alone: Excerpt, there: &There) -> Solved {
        use crate::solve::{RESIZE, XTOL};
        let wide = alone.sk.extent();
        let (key, which) = (of_part(&alone, None), of_part(&alone, Some(there)));
        let Excerpt { mut sk, params, .. } = alone;
        let as_wide = |was: f64| wide <= RESIZE * was && was <= RESIZE * wide;
        let solved = || {
            self.parts.borrow().get(&key).into_iter().flatten()
                .find(|(was, done)| *was == wide || done.holds && as_wide(*was))
                .map(|(_, done)| done.clone())
        };
        let resting = || {
            let near = |p: &crate::model::Param, &(v, scale): &(f64, f64)| {
                (p.value - v).abs() <= XTOL * v.abs().max(1.0)
                    && p.scale <= RESIZE * scale && scale <= RESIZE * p.scale
            };
            self.rests.borrow().get(&which).into_iter().flatten()
                .find(|r| {
                    as_wide(r.wide) && sk.params.iter().zip(&r.values).all(|(p, v)| near(p, v))
                })
                .map(|r| Solved { values: Vec::new(), moves: r.moves.clone(), holds: true })
        };
        let done = solved().or_else(resting).unwrap_or_else(|| {
            let before: Vec<u64> = sk.params.iter().map(|p| p.value.to_bits()).collect();
            let (holds, moves) = solve_part(&mut sk);
            let now: Vec<(f64, f64)> =
                sk.params[..params.len()].iter().map(|p| (p.value, p.scale)).collect();
            let values = (0..).zip(&now).filter(|&(q, v)| v.0.to_bits() != before[q as usize])
                .map(|(q, v)| (q, v.0)).collect();
            let done = Solved { values, moves, holds };
            self.parts.borrow_mut().entry(key).or_default().push((wide, done.clone()));
            if holds {
                let rest = Rest { values: now, moves: done.moves.clone(), wide };
                self.rests.borrow_mut().entry(which).or_default().push(rest);
            }
            done
        });
        Solved {
            values: done.values.into_iter().map(|(q, v)| (params[q as usize], v)).collect(),
            moves: done.moves.into_iter().map(|q| params[q as usize]).collect(),
            holds: done.holds,
        }
    }
}

struct Placing {
    key: [u64; 2],
    moved: Vec<(usize, f64)>,
    placed: Vec<bool>,
    even: BTreeSet<usize>,
}

/// What `place` reads of `sk`, hashed: every number (its value to the bit and whether it is
/// held), every point, line, axis, plane, lift, turned, mirrored or carried copy and constraint,
/// as their debug text writes them, and the points nothing seeds — two independent 64-bit hashes,
/// so two inputs that differ share neither.
fn fingerprint(sk: &Sketch, unseeded: &BTreeSet<usize>) -> [u64; 2] {
    let mut h = Hash::new();
    h.numbers(&sk.params);
    let _ = write!(h, "{unseeded:?}{:?}{:?}{:?}{:?}{:?}{:?}{:?}{:?}{:?}", sk.points, sk.lines,
                   sk.axes,
                   sk.frames, sk.lifts, sk.turns, sk.mirrors, sk.rigid, sk.constraints);
    h.0
}

/// All an excerpt holds of the drawing (`Excerpts::of`), hashed as `fingerprint` hashes a drawing,
/// how wide the rest of it is left out: with what its numbers are and are worth, or with which of
/// the whole drawing's they are (`which`) and whether each is held.
fn of_part(alone: &Excerpt, which: Option<&There>) -> [u64; 2] {
    let sk = &alone.sk;
    let (params, points) = (&sk.params[..alone.params.len()], &sk.points[..alone.points]);
    let mut h = Hash::new();
    if let Some(there) = which {
        for (&q, p) in alone.params.iter().zip(params) {
            h.bytes(&there.number(q).to_le_bytes());
            h.bytes(&[u8::from(p.fixed)]);
        }
    } else {
        h.numbers(params);
        for p in params {
            h.bytes(&p.scale.to_bits().to_le_bytes());
        }
    }
    let _ = write!(h, "{:?}{:?}{:?}{:?}{:?}{:?}{:?}{:?}", sk.zero, points, sk.lines, sk.circles,
                   sk.arcs, sk.axes, sk.frames, sk.lifts);
    let _ = write!(h, "{:?}{:?}{:?}{:?}", sk.rigid, sk.twins, sk.orientations, sk.constraints);
    h.0
}

/// Two independent 64-bit hashes of what is written to it.
struct Hash([u64; 2]);

impl Hash {
    fn new() -> Hash {
        Hash([0xcbf2_9ce4_8422_2325, 0x84222325cbf29ce4])
    }

    fn bytes(&mut self, bs: &[u8]) {
        for &b in bs {
            self.0[0] = (self.0[0] ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3);
            self.0[1] =
                (self.0[1] ^ u64::from(b)).wrapping_mul(0x9e37_79b9_7f4a_7c15).rotate_left(29);
        }
    }

    /// Each parameter by what placing reads of it, its value and whether it is held, not its name.
    fn numbers(&mut self, params: &[crate::model::Param]) {
        for p in params {
            self.bytes(&p.value.to_bits().to_le_bytes());
            self.bytes(&[u8::from(p.fixed)]);
        }
    }
}

impl std::fmt::Write for Hash {
    fn write_str(&mut self, s: &str) -> std::fmt::Result {
        self.bytes(s.as_bytes());
        Ok(())
    }
}

/// `place`, unsaid; and the frames turned one of several ways as near.
fn place_planes(
    sk: &mut Sketch, memo: &PlaceMemo, unseeded: &BTreeSet<usize>,
) -> (Vec<bool>, BTreeSet<usize>) {
    align(sk, |_| true);
    // a plane's normal is read off its axes: placed with them, and turned to them once they are,
    // or solved with them where a statement reads it (`solve_taken`)
    sk.seed_normals();
    let mut placed = Placed::held(sk, unseeded);
    if placed.all() {
        return (placed.turned(sk), BTreeSet::new());
    }
    let (reads, drawn) = statements(sk, &Stations::default());
    let mut taken: BTreeSet<u32> = BTreeSet::new();
    let along = sk.axes_along();
    let seeds: Vec<f64> = sk.params.iter().map(|p| p.value).collect();
    let mut scenes = Scenes::of(sk, There::default(), &reads);
    // the statements with something in them not placed yet, which are all a round has to read:
    // what is placed stays so
    let mut open: Vec<&Reads> = reads.iter().collect();
    // whether something was taken, or placed by what is said of it alone, since the last solve of
    // all that is taken
    let mut unsolved = false;
    for _ in 0..sk.frames.len() + sk.axes.len() + 1 {
        let newly = placed.carried(sk, &along, &scenes.normals);
        let before = taken.len();
        open.retain(|r| drawn.things(r, &placed) != Things::None);
        let ready = |r: &Reads| {
            r.through.iter().all(|&p| placed.planes[p]) && !drawn.waits(r, &placed)
        };
        for r in &open {
            let unplaced = r.axes.iter().any(|&k| !placed.axes[k])
                || r.planes.iter().any(|&p| !placed.planes[p]);
            if unplaced && ready(r) {
                taken.insert(r.id);
            }
        }
        // a plane placed by an axis it is said to be on is placed by what says where that axis
        // runs, though its direction is placed already
        let running = |of: &BTreeSet<u32>| -> Vec<u32> {
            let by: BTreeSet<usize> = open.iter()
                .filter(|r| r.planes.iter().any(|&p| !placed.planes[p]) && of.contains(&r.id))
                .flat_map(|r| r.stands.iter().copied()).collect();
            by.iter().flat_map(|k| scenes.saying(*k)).map(|i| &reads[i])
                .filter(|r| ready(r)).map(|r| r.id).collect()
        };
        taken.extend(running(&taken));
        unsolved |= taken.len() > before;
        if !unsolved {
            if newly {
                continue;
            }
            break;
        }
        // what is said of one thing alone places it before what ties another to it is solved
        let mut alone: BTreeSet<u32> = open.iter()
            .filter(|r| drawn.things(r, &placed) == Things::One && taken.contains(&r.id))
            .map(|r| r.id).collect();
        alone.extend(running(&alone));
        let tied = open.iter()
            .any(|r| drawn.things(r, &placed) == Things::Many && taken.contains(&r.id));
        if tied && !alone.is_empty() {
            let stood = placed.count();
            solve_alone(sk, memo, &mut scenes, &reads, &alone, &seeds, &mut placed);
            if placed.count() > stood {
                continue;
            }
        }
        unsolved = false;
        // things tied together and free to move are solved together from where each stands by what
        // it is put on, whatever waits for the drawing tied to them or not (#1955)
        let at = if tied {
            let now: Vec<&Reads> = reads.iter().filter(|r| !drawn.waits(r, &placed)).collect();
            stood(sk, memo, &now, &drawn, &along, &mut placed, &seeds, |_| true)
        } else {
            BTreeMap::new()
        };
        let mut from = seeds.clone();
        for (&q, &v) in &at {
            from[q as usize] = v;
            sk.params[q as usize].value = v;
        }
        if !at.is_empty() {
            relift(sk);
        }
        solve_taken(sk, memo, &mut scenes, &reads, &taken, &from, &mut placed);
        if !at.is_empty() {
            // and an axis along a line runs as the line now does, its frame moved
            sk.seed_normals();
            align(sk, |r| !placed.axes[r]);
            placed.stale = with_normals(sk);
        }
    }
    // a thing put on a point drawn in one nothing places waited for it, and stands with it
    let waited = |own: &[&Reads]| own.iter().any(|r| !taken.contains(&r.id));
    let all: Vec<&Reads> = reads.iter().collect();
    let mut at = stood(sk, memo, &all, &drawn, &along, &mut placed, &seeds, waited);
    // and so does one put on a point placed from a part, the point found between the two (#1955)
    let stations = Stations::of(sk, &placed, unseeded);
    if !stations.points.is_empty() {
        let (reads, drawn) = statements(sk, &stations);
        let through = |own: &[&Reads]| own.iter().any(|r| !r.stations.is_empty());
        let all: Vec<&Reads> = reads.iter().collect();
        at.extend(stood(sk, memo, &all, &drawn, &along, &mut placed, &seeds, through));
    }
    for (q, v) in at {
        sk.params[q as usize].value = v;
    }
    sk.seed_normals();
    relift(sk);
    (placed.turned(sk), placed.even)
}

/// Which axes and which planes `place` has placed so far, and which points placed from them
/// (`Stations`).  `runs`: of each axis a point in space is on, which stands by what is on it
/// (`threaded`), whether it is known where it runs, its direction apart.
#[derive(Clone)]
struct Placed {
    axes: Vec<bool>,
    planes: Vec<bool>,
    points: Vec<bool>,
    threaded: BTreeMap<usize, bool>,
    /// The frames turned one of several ways as near, which the document says none of (#1976).
    even: BTreeSet<usize>,
    /// The size of the whole drawing (`size`).
    size: f64,
    /// Whether what may say which of two ways one is turned was asked (`settled_by_more`): of every
    /// statement, taken or not.
    asked: bool,
    /// The largest number of the drawing that a scene of it does not hold (`unmoved`).
    rest: f64,
    /// The frames whose normals are to be seeded again, what they are read off having moved
    /// (`Normals`).
    stale: BTreeSet<usize>,
}

/// The frames whose normal each number is one of, or of what it is read off.
struct Normals(BTreeMap<u32, Vec<usize>>);

impl Normals {
    fn of(sk: &Sketch) -> Normals {
        let mut by: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
        for p in with_normals(sk) {
            let c = &sk.frames[p];
            let Some(n) = c.normal else { continue };
            let n = &sk.axes[n as usize];
            let off = [c.u, c.v].into_iter().flat_map(|k| sk.axes[k as usize].d).chain(c.o);
            for q in off.chain(n.d).chain(n.a) {
                by.entry(q).or_default().push(p);
            }
        }
        Normals(by)
    }

    /// The frames to seed again where number `q` has moved.
    fn by(&self, q: u32) -> impl Iterator<Item = usize> + '_ {
        self.0.get(&q).into_iter().flatten().copied()
    }

    /// `Sketch::seed_normals`, of the frames that are `stale` alone (#1986).
    fn seed(&self, sk: &mut Sketch, stale: &mut BTreeSet<usize>) {
        let mut next = BTreeSet::new();
        while let Some(p) = stale.pop_first() {
            let Some(n) = sk.frames[p].normal.map(|n| n as usize) else { continue };
            let own: Vec<u32> = sk.axes[n].d.into_iter().chain(sk.axes[n].a).collect();
            let was: Vec<u64> =
                own.iter().map(|&q| sk.params[q as usize].value.to_bits()).collect();
            sk.seed_normal(p);
            // (a frame over this normal is seeded after it, or else the next time)
            for (&q, _) in own.iter().zip(was)
                .filter(|(q, was)| sk.params[**q as usize].value.to_bits() != *was)
            {
                for f in self.by(q).filter(|f| *f != p) {
                    if f > p { stale.insert(f) } else { next.insert(f) };
                }
            }
        }
        *stale = next;
    }
}

/// The frames with a normal of their own.
fn with_normals(sk: &Sketch) -> BTreeSet<usize> {
    (0..sk.frames.len())
        .filter(|&p| sk.frames[p].chart.as_ref().is_some_and(|c| c.normal.is_some())).collect()
}

impl Placed {
    /// What stands before anything is solved: the axes held (a plane's normal with both its
    /// plane's axes) and the planes fixed.
    fn held(sk: &Sketch, unseeded: &BTreeSet<usize>) -> Placed {
        let mut axes: Vec<bool> = (0..sk.axes.len()).map(|r| held(sk, &sk.axes[r].d)).collect();
        for pl in sk.frames.iter().filter_map(|f| f.chart.as_ref()) {
            if let Some(n) = pl.normal {
                axes[n as usize] = axes[pl.u as usize] && axes[pl.v as usize];
            }
        }
        let planes = (0..sk.frames.len()).map(|p| sk.plane_fixed(p)).collect();
        let points = (0..sk.points.len()).map(|p| sk.point_held(p)).collect();
        Placed { axes, planes, points, threaded: threaded(sk), even: BTreeSet::new(),
                 size: size(sk, unseeded), asked: false, rest: 0.0, stale: with_normals(sk) }
    }

    /// The same of what `cut` holds, `rest` the largest number of what it does not.
    fn here(&self, cut: &Excerpt, rest: f64) -> Placed {
        let of = |kind: EntKind, flags: &[bool]| -> Vec<bool> {
            cut.of[&kind].iter().map(|&i| flags[i as usize]).collect()
        };
        let mut points = of(EntKind::Point, &self.points);
        points.resize(cut.sk.points.len(), true);
        Placed {
            axes: of(EntKind::Axis, &self.axes), planes: of(EntKind::Frame, &self.planes), points,
            threaded: self.threaded.iter()
                .filter_map(|(&k, &runs)| Some((cut.here(EntRef::axis(k))?.i(), runs))).collect(),
            even: BTreeSet::new(), size: self.size, asked: false, rest,
            stale: with_normals(&cut.sk),
        }
    }

    /// Whether every axis and plane is placed.
    fn all(&self) -> bool {
        self.axes.iter().all(|&b| b) && self.planes.iter().all(|&b| b)
    }

    /// How many axes, planes and points are placed.
    fn count(&self) -> usize {
        self.axes.iter().chain(&self.planes).chain(&self.points).chain(self.threaded.values())
            .filter(|&&b| b).count()
    }

    /// Which planes stand turned as the statements say: each plane both of whose axes are placed.
    fn turned(&self, sk: &Sketch) -> Vec<bool> {
        sk.frames.iter().map(|f| f.chart.as_ref()
            .is_none_or(|pl| self.axes[pl.u as usize] && self.axes[pl.v as usize])).collect()
    }

    /// What a round places with nothing solved: an axis held along a line whose ends are placed
    /// is placed with them — turned to the line here, sense and all, and held so the solve below
    /// cannot turn it round — a plane held at a place over placed axes, and a normal over placed
    /// axes. Whether anything was.
    fn carried(
        &mut self, sk: &mut Sketch, along: &[(usize, usize)], normals: &Normals,
    ) -> bool {
        let mut newly = false;
        // a line drawn over a normal runs as the frame the last round placed turns it
        normals.seed(sk, &mut self.stale);
        // a point a motion carries to a stated roll stands where the point it carries does, so a
        // valued frame's axes stand once its rest does (`Sketch::seed_carried` puts it there)
        let waiting = along.iter().any(|&(r, _)| !self.axes[r]);
        let images: BTreeMap<usize, usize> = sk.constraints[..].iter().filter(|_| waiting)
            .filter(|c| c.kind == CKind::CarriedPoint && c.states_rows() && c.stated_roll())
            .map(|c| (c.args[0].ent().i(), c.args[1].ent().i()))
            .collect();
        for &(r, l) in along {
            if !self.axes[r] && self.runs(sk, l, &images) && sk.turn_axis_along(r, l) {
                self.axes[r] = true;
                self.stale.extend(sk.axes[r].d.iter().flat_map(|&q| normals.by(q)));
                newly = true;
            }
        }
        for p in 0..sk.frames.len() {
            let Some(pl) = sk.frames[p].chart.as_ref() else { continue };
            if !self.planes[p] && held(sk, &pl.o) && self.axes[pl.u as usize] && self.axes[pl.v as usize] {
                self.planes[p] = true;
                newly = true;
            }
            if let Some(n) = pl.normal.map(|n| n as usize) {
                if !self.axes[n] && self.axes[pl.u as usize] && self.axes[pl.v as usize] {
                    self.axes[n] = true;
                    newly = true;
                }
            }
        }
        if newly {
            normals.seed(sk, &mut self.stale);
        }
        newly
    }

    /// Thing `e` taken to stand where it does: an axis, a point, or a frame with its axes and its
    /// datums.
    fn stand(&mut self, sk: &Sketch, e: EntRef) {
        match e.kind {
            EntKind::Axis => {
                self.axes[e.i()] = true;
                if let Some(runs) = self.threaded.get_mut(&e.i()) {
                    *runs = true;
                }
                return;
            }
            EntKind::Point => {
                self.points[e.i()] = true;
                return;
            }
            _ => {}
        }
        let o = sk.frames[e.i()].o;
        for (g, f) in sk.frames.iter().enumerate() {
            let Some(c) = f.chart.as_ref().filter(|c| c.o == o) else { continue };
            self.planes[g] = true;
            for k in [Some(c.u), Some(c.v), c.normal].into_iter().flatten() {
                self.axes[k as usize] = true;
            }
        }
    }

    /// Whether it is known which way line `l` runs: its ends drawn in one frame turned as it will
    /// stand, or each where it will be — held in space, or drawn in a frame placed, or the image
    /// (`images`) of a point that is.  A point held in a frame moves with the frame, so held it
    /// says nothing until the frame stands (#1910).
    fn runs(&self, sk: &Sketch, l: usize, images: &BTreeMap<usize, usize>) -> bool {
        let ends = [sk.lines[l].p1 as usize, sk.lines[l].p2 as usize]
            .map(|p| images.get(&p).copied().unwrap_or(p));
        let [a, b] = ends.map(|p| frame_of(sk, p));
        let turned = |f: usize| sk.frames[f].chart.as_ref()
            .is_some_and(|c| self.axes[c.u as usize] && self.axes[c.v as usize]);
        a == b && a.is_some_and(turned)
            || ends.into_iter().zip([a, b])
                .all(|(p, f)| f.map_or_else(|| sk.point_held(p), |f| self.planes[f]))
    }
}

/// What a statement `place` may take reads: its axes and planes, a point of a frame's own
/// standing for its frame (`own_frame`), the frames the other points it reads are drawn in (a
/// held point waits for none), and every point, whose hidden point follows the planes while it is
/// solved.  `stands`: the axes it says the place of (`Constraint::axes_placed_by`).  `puts`: what
/// it puts somewhere, and what it puts that on (`puts`), each by the axes and the frames read and
/// the points placed from parts, which are its `stations`.
/// `stated`: whether the document says it, and not what an entity is; `turns`: whether it says
/// which way things run and not where they are.
#[derive(Clone)]
struct Reads {
    id: u32,
    axes: Vec<usize>,
    stands: Vec<usize>,
    planes: Vec<usize>,
    through: Vec<usize>,
    pts: Vec<usize>,
    stations: Vec<usize>,
    puts: [Side; 2],
    stated: bool,
    turns: bool,
}

impl Reads {
    /// How much of what it reads is placed, which is never placed less.
    fn stood(&self, placed: &Placed) -> usize {
        let axes = self.axes.iter()
            .map(|&k| placed.axes[k] as usize + (placed.threaded.get(&k) == Some(&true)) as usize);
        let planes = self.planes.iter().chain(&self.through).map(|&p| placed.planes[p] as usize);
        axes.chain(planes).chain(self.stations.iter().map(|&p| placed.points[p] as usize)).sum()
    }

    /// The same as `cut` numbers what it reads.
    fn here(&self, cut: &Excerpt) -> Option<Reads> {
        let of = |kind: EntKind, is: &[usize]| -> Option<Vec<usize>> {
            is.iter().map(|&i| cut.here(EntRef::new(kind, i)).map(|e| e.i())).collect()
        };
        let side = |(axes, planes, points): &Side| -> Option<Side> {
            Some((
                of(EntKind::Axis, axes)?, of(EntKind::Frame, planes)?, of(EntKind::Point, points)?,
            ))
        };
        Some(Reads {
            id: cut.row(self.id)?, axes: of(EntKind::Axis, &self.axes)?,
            stands: of(EntKind::Axis, &self.stands)?, planes: of(EntKind::Frame, &self.planes)?,
            through: of(EntKind::Frame, &self.through)?, pts: of(EntKind::Point, &self.pts)?,
            stations: of(EntKind::Point, &self.stations)?,
            puts: [side(&self.puts[0])?, side(&self.puts[1])?],
            stated: self.stated, turns: self.turns,
        })
    }
}

/// The axes, the frames and the points (`Stations`) of one side of a statement.
type Side = (Vec<usize>, Vec<usize>, Vec<usize>);

/// **Which of its operands a statement puts on the others** (#1937), by its place among them: the
/// first, said of the rest (`a coincident b`, `a parallel b`), but where it measures from one to
/// another, the second, which stands a turn or a step on from the first (`a angle(t, about: n) b`,
/// `a distance(d, along: n) b`, and `level`, that step of none).  Told by what it says and never by
/// the word it is said with, so `seats` and its three relations written out are read alike.
pub(super) fn puts(c: &Constraint) -> usize {
    match c.kind {
        CKind::Angle | CKind::AngleAbout | CKind::PerpendicularAbout | CKind::Ordinate
        | CKind::Level => 1,
        _ => 0,
    }
}

/// What each axis stands for: a plane's `u`, `v` and normal are its plane, any other is its own.
pub(super) fn stand_for(sk: &Sketch) -> Vec<EntRef> {
    let mut of: Vec<EntRef> = (0..sk.axes.len()).map(|k| EntRef::new(EntKind::Axis, k)).collect();
    for p in 0..sk.frames.len() {
        let Some(c) = sk.frames[p].chart.as_ref() else { continue };
        for k in [Some(c.u), Some(c.v), c.normal].into_iter().flatten() {
            if of[k as usize].kind == EntKind::Axis {
                of[k as usize] = EntRef::new(EntKind::Frame, p);
            }
        }
    }
    of
}

/// How many things a statement reads that are not placed.
#[derive(Clone, Copy, PartialEq)]
enum Things {
    None,
    One,
    Many,
}

/// The planes and the axes the drawing places, and what each axis stands for.
/// Of the points placed from parts, those a statement ties to more than that (`tied`), those
/// nothing seeds, and the frame each drawn in one is drawn in (`on`).
#[derive(Clone)]
struct Drawn {
    of: Vec<EntRef>,
    by: BTreeSet<EntRef>,
    tied: BTreeSet<usize>,
    unseeded: BTreeSet<usize>,
    on: Vec<(usize, usize)>,
}

impl Drawn {
    /// The same of what `cut` holds.
    fn here(&self, cut: &Excerpt) -> Drawn {
        let points = |of: &BTreeSet<usize>| -> BTreeSet<usize> {
            of.iter().filter_map(|&p| cut.here(EntRef::point(p))).map(|e| e.i()).collect()
        };
        Drawn {
            // (what an axis that is placed stands for is never asked)
            of: cut.of[&EntKind::Axis].iter().enumerate()
                .map(|(i, &k)| cut.here(self.of[k as usize]).unwrap_or(EntRef::axis(i))).collect(),
            by: self.by.iter().filter_map(|&e| cut.here(e)).collect(),
            tied: points(&self.tied), unseeded: points(&self.unseeded),
            on: self.on.iter().filter_map(|&(p, f)| {
                Some((cut.here(EntRef::point(p))?.i(), cut.here(EntRef::frame(f))?.i()))
            }).collect(),
        }
    }

    /// The things a statement reads that are not placed.
    fn unplaced(&self, r: &Reads, placed: &Placed) -> BTreeSet<EntRef> {
        self.of_side((&r.axes, &r.planes, &r.stations), placed).collect()
    }

    /// How many those are, told without listing them.
    fn things(&self, r: &Reads, placed: &Placed) -> Things {
        let mut of = self.of_side((&r.axes, &r.planes, &r.stations), placed);
        match of.next() {
            None => Things::None,
            Some(first) if of.all(|e| e == first) => Things::One,
            Some(_) => Things::Many,
        }
    }

    /// The things not placed among these axes, frames and points.
    fn of_side<'a>(
        &'a self, (axes, planes, points): (&'a [usize], &'a [usize], &'a [usize]),
        placed: &'a Placed,
    ) -> impl Iterator<Item = EntRef> + 'a {
        let open = |k: usize| !placed.axes[k] || placed.threaded.get(&k) == Some(&false);
        axes.iter().filter(move |&&k| open(k)).map(|&k| self.of[k])
            .chain(planes.iter().filter(|&&p| !placed.planes[p])
                .map(|&p| EntRef::new(EntKind::Frame, p)))
            .chain(points.iter().filter(|&&p| !placed.points[p]).map(|&p| EntRef::point(p)))
    }

    /// Whether a statement is between two things not placed, one of which the drawing places.
    fn waits(&self, r: &Reads, placed: &Placed) -> bool {
        !self.by.is_empty() && self.things(r, placed) == Things::Many
            && self.of_side((&r.axes, &r.planes, &r.stations), placed).any(|e| self.by.contains(&e))
    }

    /// What a statement puts somewhere and what it puts that on, each the outermost thing not
    /// placed that it is of: a part, for all that rides on the part's frame.
    fn puts(&self, sk: &Sketch, r: &Reads, placed: &Placed) -> [BTreeSet<EntRef>; 2] {
        [0, 1].map(|side| {
            let (axes, planes, points) = &r.puts[side];
            self.of_side((axes, planes, points), placed).map(|e| outermost(sk, e, placed)).collect()
        })
    }

    /// What each of the statements `own` puts on what, and whether it says which way things run
    /// alone; and each point of theirs on the frame it is drawn in.
    fn said<'a>(
        &self, sk: &Sketch, own: impl Iterator<Item = &'a Reads> + Clone, placed: &Placed,
    ) -> Vec<(bool, [BTreeSet<EntRef>; 2])> {
        let on = self.seated(sk, own.clone(), placed);
        own.map(|r| (r.turns, self.puts(sk, r, placed)))
            .chain(on.into_iter().map(|sides| (false, sides))).collect()
    }

    /// Each point of the statements `own` on the frame it is drawn in.
    fn seated<'a>(
        &self, sk: &Sketch, own: impl Iterator<Item = &'a Reads>, placed: &Placed,
    ) -> Vec<[BTreeSet<EntRef>; 2]> {
        let read: BTreeSet<usize> = own.flat_map(|r| r.stations.iter().copied()).collect();
        self.on.iter().filter(|(p, _)| read.contains(p)).map(|&(p, f)| {
            [self.of_side((&[], &[], &[p]), placed).collect(),
             self.of_side((&[], &[f], &[]), placed).map(|e| outermost(sk, e, placed)).collect()]
        }).collect()
    }
}

/// The outermost frame not placed that `e` rides on, or `e` itself.
fn outermost(sk: &Sketch, e: EntRef, placed: &Placed) -> EntRef {
    let under = |p: usize| sk.frames[p].rides.iter().map(|&g| g as usize)
        .find(|&g| sk.frames[g].chart.is_some() && !placed.planes[g]);
    match e.kind {
        EntKind::Frame => EntRef::new(EntKind::Frame, under(e.i()).unwrap_or(e.i())),
        _ => e,
    }
}

/// The statements that may place an axis or a plane, with what each reads (`Reads`): none of the
/// intrinsic rows, a normal's, a point measured from a frame's own point in space, or one reading
/// a point in space the drawing places — and the planes and axes those last speak of.  One reading
/// such a point of `stations` may place it, from what it says it stands on.
fn statements(sk: &Sketch, stations: &Stations) -> (Vec<Reads>, Drawn) {
    let mut reads: Vec<Reads> = Vec::new();
    let mut drawn = Drawn {
        of: stand_for(sk), by: BTreeSet::new(), tied: stations.tied.clone(),
        unseeded: stations.unseeded.clone(),
        on: stations.points.iter().filter_map(|&p| Some((p, frame_of(sk, p)?))).collect(),
    };
    let threaded = threaded(sk);
    let normals: BTreeSet<usize> = sk.frames.iter().filter_map(|f| f.chart.as_ref()?.normal.map(|n| n as usize))
        .collect();
    for c in sk.constraints.iter().filter(|c| c.acts()) {
        if of_itself(c) {
            continue;
        }
        let found = plain(c);
        let station = |p: &usize| found && stations.points.contains(p);
        // a row of the drawing's own over a normal (`Chart::normal`): its own rows, and those of a
        // plane built over one, which a normal read off its plane's axes places
        let normal = |e: &EntRef| e.kind == EntKind::Axis && normals.contains(&e.i());
        if c.is_intrinsic() && c.entities().iter().any(normal) {
            continue;
        }
        // a point measured from a frame's own point in space — an ordinate, a height off its
        // origin — is the drawing placed by the frame, not the frame by the drawing, unless the
        // point is a frame's own too
        let from_own = || own_frame(sk, c.args[0].ent().i()).is_some();
        let measured = || {
            let to = c.args[1].ent().i();
            !sk.point_held(to) && !station(&to)
        };
        if c.form().is_some_and(|f| f.in_space()) && from_own() && measured() {
            continue;
        }
        let (mut axes, mut planes, mut pts) = (Vec::new(), Vec::new(), Vec::new());
        let mut sides: [Side; 2] = Default::default();
        // an axis a point is raised along runs through what is said to be on it, and is put on that
        let through = c.axes_placed_by()
            .find(|k| !stations.points.is_empty() && threaded.contains_key(k));
        for (i, e) in c.entities().into_iter().enumerate() {
            let put = match through {
                Some(k) => e == EntRef::new(EntKind::Axis, k),
                None => i == puts(c),
            };
            let side = &mut sides[usize::from(!put)];
            match e.kind {
                EntKind::Axis => side.0.push(e.i()),
                EntKind::Frame => side.1.push(e.i()),
                _ => {
                    let mut own = Vec::new();
                    points(sk, e, &mut own, 0);
                    let (found, own): (Vec<_>, Vec<_>) = own.into_iter().partition(station);
                    side.1.extend(own.into_iter().filter_map(|p| frame_of(sk, p)));
                    side.2.extend(found);
                }
            }
            match e.kind {
                EntKind::Axis => axes.push(e.i()),
                EntKind::Frame => planes.push(e.i()),
                _ => points(sk, e, &mut pts, 0),
            }
        }
        let mut drawn_in = Vec::new();
        let mut drawing = false;
        let read: Vec<usize> = pts.iter().copied().filter(station).collect();
        for &p in &pts {
            match (frame_of(sk, p), sk.point_held(p)) {
                // a point of the frame's own, which stands where the frame does and so places it:
                // a frame an instance stands in by its `std.origin` (#764); one held already
                // places nothing
                (Some(f), true) => {
                    if !sk.plane_fixed(f) && !planes.contains(&f) {
                        planes.push(f);
                    }
                }
                // drawn in a frame: read through it once the frame stands
                (Some(f), false) => drawn_in.push(f),
                // held in space: where it is said to be
                (None, true) => {}
                // a point in space that is not held is the drawing's to place, never a frame's, but
                // where what is said of it places it from one
                (None, false) => drawing |= !station(&p),
            }
        }
        for &pl in &planes {
            axes.extend([sk.frames[pl].u as usize, sk.frames[pl].v as usize]);
        }
        // one off its frame's origin is where the axes of the datum it is drawn in put it, and a
        // front's rises along its frame's normal
        if !read.is_empty() || through.is_some() {
            let off = pts.iter().filter(|&&p| sk.point_held(p) && sk.point_xy(p) != (0.0, 0.0));
            axes.extend(off.filter_map(|&p| sk.frames[sk.frame_drawn_in(p)?].chart.as_ref())
                .flat_map(|c| [c.u as usize, c.v as usize]));
        }
        if drawing {
            let of = &drawn.of;
            drawn.by.extend(axes.iter().map(|&k| of[k]));
            drawn.by.extend(planes.iter().map(|&p| EntRef::new(EntKind::Frame, p)));
        }
        if drawing || axes.is_empty() && planes.is_empty() && read.is_empty() {
            continue;
        }
        let stands = c.axes_placed_by().collect();
        let stated = !c.is_intrinsic();
        // (which way a line through a point runs is where the point is)
        let turns = read.is_empty() && c.kind.spec().iter()
            .all(|(_, k)| !k.is_entity() || *k == SpecKind::Direction);
        reads.push(Reads {
            id: c.id, axes, stands, planes, through: drawn_in, pts, stations: read, puts: sides,
            stated, turns,
        });
    }
    (reads, drawn)
}

/// Whether `c` is no statement about where things stand: what ties a hidden point to the point it
/// lifts, an axis's own rows and a drag's.
pub(super) fn of_itself(c: &Constraint) -> bool {
    matches!(c.kind, CKind::Lift | CKind::ChartLift | CKind::AxisUnit | CKind::AxisFoot
        | CKind::DragTarget | CKind::DragSeen)
}

/// Whether `c` is said of points, lines, axes and planes alone, and reads no number of its own:
/// what a point may be placed by, those it is said of standing.
fn plain(c: &Constraint) -> bool {
    c.kind.spec().iter().all(|(_, k)| *k != SpecKind::Param) && c.entities().iter().all(|e| {
        matches!(e.kind, EntKind::Point | EntKind::Line | EntKind::Axis | EntKind::Frame)
    })
}

/// **The axes that stand by what is on them** (#1955): each of its own, no plane's, that a point in
/// space nothing holds is said to be on, as one a point is raised along; with whether it is held
/// where it runs.
pub(super) fn threaded(sk: &Sketch) -> BTreeMap<usize, bool> {
    let loose = |e: EntRef| {
        let mut pts = Vec::new();
        points(sk, e, &mut pts, 0);
        pts.into_iter().any(|p| frame_of(sk, p).is_none() && !sk.point_held(p))
    };
    let on: BTreeSet<usize> = sk.constraints.iter().filter(|c| c.acts() && !of_itself(c))
        .filter(|c| c.axes_placed_by().next().is_some() && c.entities().into_iter().any(loose))
        .flat_map(|c| c.axes_placed_by().collect::<Vec<_>>()).collect();
    if on.is_empty() {
        return BTreeMap::new();
    }
    let of = stand_for(sk);
    on.into_iter().filter(|&k| of[k].kind == EntKind::Axis)
        .map(|k| (k, held(sk, &sk.axes[k].a))).collect()
}

/// **The points placed from parts** (#1955): each the document holds nowhere, in space or drawn in
/// a frame not placed, that a statement ties to a part, itself or through others such — for one
/// drawn in a frame, a part other than that it is drawn in.  What is said of one puts it on a part,
/// or a part on it, as a mate puts one part on another, so it is one of the things that stand in
/// turn (`stood`): a part, then what is placed from it, then what is put on that.  Told by what is
/// said of the point and never by the word it is said with.
#[derive(Default)]
struct Stations {
    points: BTreeSet<usize>,
    /// Those that something besides the `plain` statements reads, which may be what says where they
    /// are, and those tied to one: none of them stands but where the plain ones put it.
    tied: BTreeSet<usize>,
    /// Those, none of them `tied`, that the document says no start of.
    unseeded: BTreeSet<usize>,
}

impl Stations {
    fn of(sk: &Sketch, placed: &Placed, unseeded: &BTreeSet<usize>) -> Stations {
        let part = |p: usize| sk.frames[p].chart.as_ref().is_some_and(|c| c.square);
        if !(0..sk.frames.len()).any(|p| part(p) && !placed.planes[p]) {
            return Stations::default();
        }
        // a copy follows what it is a copy of
        let copies: BTreeSet<EntRef> = sk.turns.iter().map(|t| t.copy)
            .chain(sk.mirrors.iter().map(|m| m.copy)).collect();
        let frames: Vec<Option<usize>> = (0..sk.points.len()).map(|p| frame_of(sk, p)).collect();
        let mut open: BTreeSet<usize> = (0..sk.points.len()).filter(|&p| {
            sk.has_place(p) && !sk.point_held(p) && !copies.contains(&EntRef::point(p))
                && frames[p].is_none_or(|f| !placed.planes[f])
        }).collect();
        if open.is_empty() {
            return Stations::default();
        }
        let mut owner: BTreeMap<u32, usize> = BTreeMap::new();
        for &p in &open {
            owner.extend(sk.entity_params(EntRef::point(p)).into_iter().map(|q| (q, p)));
        }
        for l in sk.lifts.iter().filter(|l| open.contains(&(l.point as usize))) {
            owner.extend(l.x.map(|q| (q, l.point as usize)));
        }
        // each plain statement by the points it reads, and by the things it reads besides
        let of = stand_for(sk);
        let mut rows: Vec<(Vec<usize>, BTreeSet<EntRef>)> = Vec::new();
        let mut tied: BTreeSet<usize> = BTreeSet::new();
        for c in sk.constraints.iter().filter(|c| c.acts() && !of_itself(c)) {
            if !plain(c) {
                tied.extend(c.params(sk).iter().filter_map(|q| owner.get(q)));
                continue;
            }
            let (mut pts, mut things) = (Vec::new(), BTreeSet::new());
            for e in c.entities() {
                match e.kind {
                    EntKind::Axis if !placed.axes[e.i()] => {
                        things.insert(of[e.i()]);
                    }
                    EntKind::Axis => {}
                    EntKind::Frame => {
                        things.insert(e);
                    }
                    _ => points(sk, e, &mut pts, 0),
                }
            }
            things.extend(pts.iter().filter(|&&p| sk.point_held(p)).filter_map(|&p| frames[p])
                .map(|f| EntRef::new(EntKind::Frame, f)));
            things.retain(|e| e.kind != EntKind::Frame || !placed.planes[e.i()]);
            pts.retain(|p| open.contains(p));
            if !pts.is_empty() {
                let things = things.into_iter().map(|e| outermost(sk, e, placed)).collect();
                rows.push((pts, things));
            }
        }
        // the points of every statement that reads `p`
        let mut reading: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for (k, (pts, _)) in rows.iter().enumerate() {
            for &p in pts {
                reading.entry(p).or_default().push(k);
            }
        }
        let with = |p: usize| {
            reading.get(&p).into_iter().flatten().flat_map(|&k| rows[k].0.iter().copied())
        };
        // one drawn in a frame that more is said of is the frame's drawing, read where it is seeded
        let drawing = |p: &usize| frames[*p].is_some();
        let mut out: Vec<usize> = tied.iter().copied().filter(drawing).collect();
        while let Some(p) = out.pop() {
            if open.remove(&p) {
                out.extend(with(p).filter(drawing));
            }
        }
        let own = |p: usize| {
            frames[p].map(|f| outermost(sk, EntRef::new(EntKind::Frame, f), placed))
        };
        let mut next: Vec<usize> = rows.iter().flat_map(|(pts, things)| {
            pts.iter().copied().filter(|&p| things.iter().any(|&e| {
                e.kind == EntKind::Frame && Some(e) != own(p)
            }))
        }).collect();
        let mut points = BTreeSet::new();
        while let Some(p) = next.pop() {
            if open.contains(&p) && points.insert(p) {
                next.extend(with(p));
            }
        }
        // nor does one tied to a point such
        let mut next: Vec<usize> = tied.iter().copied().collect();
        while let Some(p) = next.pop() {
            next.extend(with(p).filter(|&p| tied.insert(p)));
        }
        tied.retain(|p| points.contains(p));
        // (what is said of a tied one besides may be what says where it is)
        let unseeded = unseeded.iter().filter(|p| points.contains(p) && !tied.contains(p))
            .copied().collect();
        Stations { points, tied, unseeded }
    }
}

/// The frame point `p` is drawn in, a plane or a spatial chart, read as the frame it stands for:
/// a frame's standard datum (`Sketch::plane_at`) stands at its frame's own place, over its axes
/// and normal, and is that frame — the first chart standing there (#764).
pub(super) fn frame_of(sk: &Sketch, p: usize) -> Option<usize> {
    let pt = &sk.points[p];
    let o = sk.frames[pt.plane.or(pt.chart)? as usize].chart.as_ref()?.o;
    sk.frames.iter().position(|g| g.chart.as_ref().is_some_and(|c| c.o == o))
}

/// The frame point `p` is a point of the frame's own of: held where `frame_of` draws it, as its
/// origin is held at `(0, 0)`, so standing where the frame does.
fn own_frame(sk: &Sketch, p: usize) -> Option<usize> {
    frame_of(sk, p).filter(|_| sk.point_held(p))
}

/// **Where things tied together and not placed stand** (#1910, #1937), nothing held saying which of
/// them is to stand still: solved in one search they share out the move between them, and where it
/// stops is the order of its rows.  What is said says it: a statement puts one thing on another
/// (`puts`), so a thing put on none of the others stands where it is, by what is said of it alone,
/// and what is put on it is solved after it, outwards, as a part seated on something held is, each
/// with what its body holds after it.  Where that meets no answer — a thing put on two that both
/// stand where no one place is on both — that thing stands first instead, and they come to it.
/// Where two are each put on the other, a statement of which way one is turned gives way to one
/// of where it is put.  Things each put on another by their places, round a ring, say of none that
/// it stands, and are solved together.
///
/// A point placed from a part (`Stations`) is one of the things: put on the part, it stands once
/// the part does, and what is put on it after it.  Of a part and a point each put on the other the
/// part stands; and a point nothing seeds says nothing of where it stands, so one put on nothing is
/// put on what is put on it, and where it has to stand first it starts where no order says.
///
/// The numbers of each group of things so tied that meets all that is said of it, of those `pick`
/// takes by their statements; of a group that does not, or that the drawing places (`Drawn::by`),
/// none.  Of `placed` only what was turned one of several ways as near is written (`Placed::even`).
fn stood(
    sk: &Sketch, memo: &PlaceMemo, reads: &[&Reads], drawn: &Drawn, along: &[(usize, usize)],
    placed: &mut Placed, seeds: &[f64], pick: impl Fn(&[&Reads]) -> bool,
) -> BTreeMap<u32, f64> {
    let things: Vec<BTreeSet<EntRef>> = reads.iter()
        .map(|r| drawn.puts(sk, r, placed).into_iter().flatten().collect()).collect();
    if things.iter().all(|t| t.is_empty()) {
        return BTreeMap::new();
    }
    let (was, mut even) = (placed, BTreeSet::new());
    let placed: &Placed = was;
    let seated = drawn.seated(sk, reads.iter().copied(), placed).into_iter()
        .map(|sides| sides.into_iter().flatten().collect());
    let tied: Vec<BTreeSet<EntRef>> = things.iter().cloned().chain(seated).collect();
    let groups: Vec<BTreeSet<EntRef>> = joined(&tied).into_iter().map(|(group, _)| group).collect();
    let by: BTreeSet<EntRef> = drawn.by.iter().map(|&e| outermost(sk, e, placed)).collect();
    // the statements of each group, and the frames that ride on its things
    let of: BTreeMap<EntRef, usize> =
        groups.iter().enumerate().flat_map(|(i, g)| g.iter().map(move |&e| (e, i))).collect();
    let mut said: Vec<Vec<&Reads>> = vec![Vec::new(); groups.len()];
    for (&r, things) in reads.iter().zip(&things) {
        if let Some(e) = things.first() {
            said[of[e]].push(r);
        }
    }
    let mut riding: Vec<Vec<usize>> = vec![Vec::new(); groups.len()];
    for p in sk.charted() {
        if let Some(&g) = of.get(&outermost(sk, EntRef::frame(p), placed)) {
            riding[g].push(p);
        }
    }
    let mut out = BTreeMap::new();
    // a point nothing seeds started by its place among the points, which the order chooses
    let mut seeds = seeds.to_vec();
    let mut from: Vec<f64> = sk.params.iter().map(|p| p.value).collect();
    for &p in &drawn.unseeded {
        let (x, y) = super::entities::scatter(0);
        for (q, v) in sk.point_params(p).into_iter().zip([x, y]) {
            from[q as usize] = v;
            seeds[q as usize] = v;
        }
    }
    let lifted: BTreeSet<u32> = sk.lifts.iter().flat_map(|l| l.x).collect();
    // (a plane on a point keeps its seed until the point is found)
    let part = |e: &EntRef| {
        e.kind == EntKind::Frame && sk.frames[e.i()].chart.as_ref().is_some_and(|c| c.square)
    };
    // each is tried in the part of the drawing it is, and the whole of it copied for none but one
    // that is no part by itself (#1986)
    let mut stage: Option<Stage> = None;
    for (g, group) in groups.iter().enumerate().filter(|(_, g)| g.is_disjoint(&by)) {
        let own = &said[g];
        let tied = group.len() > 1 || own.iter().any(|r| drawn.things(r, placed) == Things::Many);
        let parts = group.iter().any(part) || own.iter().all(|r| r.stations.is_empty());
        if !tied || !parts || !pick(own) {
            continue;
        }
        let stage = stage.get_or_insert_with(|| Stage::of(sk, &from));
        // what reads none of their numbers is the drawing of one, a bore's radius say, and says
        // nothing of where it stands
        let put = numbers(sk, group, &riding[g]);
        let of_them: BTreeSet<u32> = own.iter().map(|r| &sk.constraints[stage.rows[&r.id]])
            .filter(|c| c.params(sk).iter().any(|q| put.contains(q) || lifted.contains(q)))
            .map(|c| c.id).collect();
        let scene = stage.scene(own, &riding[g], drawn, along, placed, &seeds)
            .unwrap_or_else(|| stage.whole(own, drawn, along, placed, &seeds));
        let here = scene.of.as_ref().map_or(&stage.sk, |cut| &cut.sk);
        let of_them = of_them.into_iter().filter_map(|id| scene.row(id)).collect();
        for order in [Order::Outwards, Order::Forked, Order::Together] {
            let mut part = here.clone();
            let turned = outwards(&mut part, memo, &scene, order);
            let Some(turned) = turned.filter(|_| met(&part, &of_them)) else { continue };
            even.extend(turned.into_iter().map(|p| scene.frame_there(p)));
            out.extend(put.iter().filter_map(|&q| {
                Some((q, part.params[scene.number(q)? as usize].value))
            }));
            break;
        }
    }
    was.even.extend(even);
    out
}

/// The sets joined where they share something, each with the places of those it came of: in the
/// order of the last of them, and one of nothing in none.
pub(super) fn joined<T: Ord + Copy>(sets: &[BTreeSet<T>]) -> Vec<(BTreeSet<T>, Vec<usize>)> {
    // each led by the last it is joined to
    let mut led = crate::graph::UnionFind::new(sets.len());
    let mut first: BTreeMap<T, usize> = BTreeMap::new();
    for (i, set) in sets.iter().enumerate() {
        for &e in set {
            let at = *first.entry(e).or_insert(i);
            let (a, b) = (led.find(at), led.find(i));
            led.union(a.max(b), a.min(b));
        }
    }
    let mut groups: BTreeMap<usize, (BTreeSet<T>, Vec<usize>)> = BTreeMap::new();
    for (i, set) in sets.iter().enumerate().filter(|(_, set)| !set.is_empty()) {
        let group = groups.entry(led.find(i)).or_default();
        group.0.extend(set);
        group.1.push(i);
    }
    groups.into_values().collect()
}

/// **A group of things tied together, as `outwards` reads it**: the statements said of them and all
/// these read, numbered as the part of the drawing they are (`of`), or as the drawing itself.
struct Scene {
    of: Option<Excerpt>,
    reads: Vec<Reads>,
    drawn: Drawn,
    along: Vec<(usize, usize)>,
    placed: Placed,
    seeds: Vec<f64>,
}

impl Scene {
    /// What the drawing's row `id` and its number `q` are here, and what frame `p` here is there.
    fn row(&self, id: u32) -> Option<u32> {
        self.of.as_ref().map_or(Some(id), |cut| cut.row(id))
    }

    fn number(&self, q: u32) -> Option<u32> {
        self.of.as_ref().map_or(Some(q), |cut| cut.number(q))
    }

    fn frame_there(&self, p: usize) -> usize {
        self.of.as_ref().map_or(p, |cut| cut.of[&EntKind::Frame][p] as usize)
    }
}

/// **The drawing `stood` tries each group in**: where its points start, and what each scene of it is
/// found by, read once for them all.
struct Stage {
    sk: Sketch,
    from: Option<Excerpts>,
    rows: BTreeMap<u32, usize>,
    /// The numbers, the largest first, by how large each is.
    sizes: Vec<(f64, u32)>,
}

impl Stage {
    fn of(sk: &Sketch, from: &[f64]) -> Stage {
        let mut sk = sk.clone();
        for (p, &v) in sk.params.iter_mut().zip(from) {
            p.value = v;
        }
        let mut sizes: Vec<(f64, u32)> = (0..).zip(from).map(|(q, v)| (v.abs(), q)).collect();
        sizes.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
        Stage {
            from: Excerpts::scenes(&sk),
            rows: sk.constraints.iter().enumerate().map(|(i, c)| (c.id, i)).collect(), sizes, sk,
        }
    }

    /// The statements `own` and the frames `riding` on what they are said of, as a part of the
    /// drawing; `None` where one reads what no part says.
    fn scene(
        &self, own: &[&Reads], riding: &[usize], drawn: &Drawn, along: &[(usize, usize)],
        placed: &Placed, seeds: &[f64],
    ) -> Option<Scene> {
        let rows: Vec<usize> = own.iter().map(|r| self.rows[&r.id]).collect();
        let with: Vec<EntRef> = riding.iter().map(|&p| EntRef::frame(p)).collect();
        let cut = self.from.as_ref()?.scene(&self.sk, &rows, &with, |k| !placed.axes[k])?;
        let reads = own.iter().map(|r| r.here(&cut)).collect::<Option<Vec<_>>>()?;
        let along = along.iter().filter(|(r, _)| !placed.axes[*r]).filter_map(|&(r, l)| {
            let (r, l) = (cut.here(EntRef::axis(r))?, cut.here(EntRef::new(EntKind::Line, l))?);
            Some((r.i(), l.i()))
        }).collect::<Vec<_>>();
        // (where a motion carries a point a line ends at is the drawing's to say)
        if !along.is_empty() && self.sk.constraints.iter().any(|c| c.kind == CKind::CarriedPoint) {
            return None;
        }
        let rest = self.sizes.iter().find(|(_, q)| cut.number(*q).is_none()).map_or(0.0, |s| s.0);
        Some(Scene {
            reads, drawn: drawn.here(&cut), along, placed: placed.here(&cut, rest),
            seeds: seeds_here(seeds, &cut), of: Some(cut),
        })
    }

    /// The same, the drawing itself the part.
    fn whole(
        &self, own: &[&Reads], drawn: &Drawn, along: &[(usize, usize)], placed: &Placed,
        seeds: &[f64],
    ) -> Scene {
        Scene {
            of: None, reads: own.iter().map(|&r| r.clone()).collect(), drawn: drawn.clone(),
            along: along.to_vec(), placed: placed.clone(), seeds: seeds.to_vec(),
        }
    }
}

/// What each thing is put on, and through that on what: itself among them.
struct Put {
    under: BTreeMap<EntRef, BTreeSet<EntRef>>,
}

impl Put {
    /// Of statements, each by the things it puts and those it puts them on.
    fn read<'a>(sides: impl Iterator<Item = &'a [BTreeSet<EntRef>; 2]>) -> Put {
        let mut on: BTreeMap<EntRef, BTreeSet<EntRef>> = BTreeMap::new();
        for [put, under] in sides {
            for e in put.iter().chain(under) {
                on.entry(*e).or_default().insert(*e);
            }
            for e in put {
                on.entry(*e).or_default().extend(under);
            }
        }
        let under = on.keys().map(|&e| {
            let (mut seen, mut next) = (BTreeSet::from([e]), vec![e]);
            while let Some(e) = next.pop() {
                next.extend(on[&e].iter().filter(|&&u| seen.insert(u)));
            }
            (e, seen)
        }).collect();
        Put { under }
    }

    /// The things put on nothing but points that nothing seeds and that are put on no part, and on
    /// one another: each such point put on what is put on it instead.
    fn unseeded(
        puts: &mut [(bool, [BTreeSet<EntRef>; 2])], unseeded: &BTreeSet<EntRef>,
    ) -> Put {
        let mut left = unseeded.clone();
        loop {
            let on = Put::read(puts.iter().map(|(_, sides)| sides));
            let loose: BTreeSet<EntRef> = on.last().into_iter().filter(|l| l.is_subset(&left))
                .flatten().collect();
            if loose.is_empty() {
                return on;
            }
            for (_, [put, under]) in puts.iter_mut() {
                let (points, rest): (BTreeSet<EntRef>, BTreeSet<EntRef>) =
                    under.iter().copied().partition(|e| loose.contains(e));
                if !points.is_empty() && put.is_disjoint(&loose) {
                    *under = rest.union(put).copied().collect();
                    *put = points;
                }
            }
            left.retain(|e| !loose.contains(e));
        }
    }

    /// What is put on nothing: one thing, or a ring of things put on one another and on no other.
    fn last(&self) -> Vec<BTreeSet<EntRef>> {
        let rings: BTreeSet<&BTreeSet<EntRef>> = self.under.iter()
            .filter(|(e, under)| under.iter().all(|u| self.under[u].contains(e)))
            .map(|(_, under)| under).collect();
        rings.into_iter().cloned().collect()
    }

    /// What stands of each of those, `puts` the statements they were read from, each with whether it
    /// says which way things run alone: the thing itself, or of a ring the one its places put on no
    /// other — a ring by which way things are turned alone is none by where they are put — and the
    /// ring whole where they say none.  A ring through points alone back to one part is that
    /// part's.
    fn standing(&self, puts: &[(bool, [BTreeSet<EntRef>; 2])]) -> Vec<BTreeSet<EntRef>> {
        // the statements by one of what each reads, so a ring is asked of those that read one of it
        // and not of every one (#1986)
        let mut by: BTreeMap<EntRef, Vec<&[BTreeSet<EntRef>; 2]>> = BTreeMap::new();
        for (_, sides) in puts.iter().filter(|(turns, _)| !turns) {
            if let Some(&e) = sides.iter().flatten().next() {
                by.entry(e).or_default().push(sides);
            }
        }
        self.last().into_iter().map(|ring| {
            let within = ring.iter().filter_map(|e| by.get(e)).flatten().copied()
                .filter(|sides| sides.iter().flatten().all(|e| ring.contains(e)));
            let stands = match &Put::read(within).last()[..] {
                [one] => one.clone(),
                _ => ring,
            };
            let parts: BTreeSet<EntRef> =
                stands.iter().copied().filter(|e| e.kind != EntKind::Point).collect();
            if parts.len() == 1 { parts } else { stands }
        }).collect()
    }

    /// The things put on two of those, and on nothing else that is.
    fn forks(&self) -> BTreeSet<EntRef> {
        let last = self.last();
        let two = |e: &EntRef| last.iter().filter(|l| !l.is_disjoint(&self.under[e])).count() > 1;
        self.under.iter().filter(|(e, under)| two(e)
            && under.iter().all(|u| self.under[u].contains(e) || !two(u)))
            .map(|(e, _)| *e).collect()
    }
}

/// **The rings of things put on one another and held by nothing** (#1937), by what the statements
/// say and nothing solved: `Put::standing` names no one of them that stands still.  None of what is
/// tied to a thing held — one fixed, in all its numbers or some, or said of something that stands —
/// nor to one the drawing places, which what it is drawn from may hold.
fn rings(sk: &Sketch) -> Vec<BTreeSet<EntRef>> {
    let placed = Placed::held(sk, &BTreeSet::new());
    if placed.all() {
        return Vec::new();
    }
    let stations = Stations::of(sk, &placed, &BTreeSet::new());
    let (reads, drawn) = statements(sk, &stations);
    let puts = drawn.said(sk, reads.iter(), &placed);
    let on = Put::read(puts.iter().map(|(_, sides)| sides));
    let mut ringed = on.standing(&puts);
    // a point between two of them is no part that stands
    for ring in &mut ringed {
        ring.retain(|e| e.kind != EntKind::Point);
    }
    ringed.retain(|ring| ring.len() > 1);
    if ringed.is_empty() {
        return ringed;
    }
    let stands = |r: &Reads| r.axes.iter().any(|&k| placed.axes[k])
        || r.planes.iter().any(|&p| placed.planes[p])
        || r.pts.iter().any(|&p| !r.stations.contains(&p)
            && frame_of(sk, p).is_none_or(|f| placed.planes[f]));
    let fixed = |e: &EntRef| {
        let axis = |k: usize| sk.axes[k].d.into_iter().chain(sk.axes[k].a).collect::<Vec<u32>>();
        let own: Vec<u32> = match (e.kind, sk.frames.get(e.i()).and_then(|f| f.chart.as_ref())) {
            (EntKind::Frame, Some(c)) => c.o.into_iter().chain(axis(c.u as usize))
                .chain(axis(c.v as usize)).collect(),
            (EntKind::Axis, _) => axis(e.i()),
            _ => Vec::new(),
        };
        own.iter().any(|&q| sk.params[q as usize].fixed)
    };
    let mut held: BTreeSet<EntRef> = drawn.by.iter().map(|&e| outermost(sk, e, &placed)).collect();
    held.extend(drawn.tied.iter().map(|&p| EntRef::point(p)));
    held.extend(on.under.keys().filter(|e| fixed(e)));
    for (_, (_, sides)) in reads.iter().zip(&puts).filter(|(r, _)| stands(r)) {
        held.extend(sides.iter().flatten());
    }
    // and what is tied to one, either way round
    loop {
        let before = held.len();
        for (_, sides) in &puts {
            if sides.iter().flatten().any(|e| held.contains(e)) {
                held.extend(sides.iter().flatten());
            }
        }
        if held.len() == before {
            break;
        }
    }
    ringed.retain(|ring| ring.is_disjoint(&held));
    ringed
}

/// W126 for each ring of things put on one another and held by nothing (`rings`), which is solved
/// all the same, its parts sharing the move between them.  Said once, at the declaration of the
/// first of them by name: no one of them is first by what the document says, and by where a
/// statement is written would say it elsewhere in another order.
pub(super) fn unheld(sk: &Sketch, map: &SourceMap, place: &super::refused::Placing) -> Vec<Diag> {
    // an instance by its own name, which its frame is keyed by
    let instances: BTreeMap<EntRef, &str> = map.keys()
        .filter_map(|(k, e)| Some((e, crate::flatten::frame_instance(k)?))).collect();
    let mut found: Vec<Vec<(String, EntRef)>> = rings(sk).into_iter().map(|ring| {
        let mut ring: Vec<(String, EntRef)> = ring.into_iter()
            .map(|e| (called(e, &instances, map), e)).collect();
        ring.sort();
        ring
    }).collect();
    found.sort();
    found.into_iter().filter_map(|ring| {
        let names: Vec<String> = ring.iter().map(|(n, _)| format!("`{n}`")).collect();
        let (last, rest) = names.split_last()?;
        let (span, stmt, message) = place.said(map.site_of(ring[0].1), format!(
            "{} and {last} are held only by one another, so nothing says which of them stands \
             still: hold one of them, as by seating it on `std.origin`", rest.join(", ")));
        Some(Diag::new(Code::W126, span, stmt, message))
    }).collect()
}

/// W126 for each part its mates hold turned more than one way as near to where it is drawn
/// (`Placed::even`, #1976): it stands in the one `Said::least` takes, which nothing the document
/// says chose.  Said at the part's declaration.
pub(super) fn unsaid(
    memo: &PlaceMemo, sk: &Sketch, map: &SourceMap, place: &super::refused::Placing,
) -> Vec<Diag> {
    let instances: BTreeMap<EntRef, &str> = map.keys()
        .filter_map(|(k, e)| Some((e, crate::flatten::frame_instance(k)?))).collect();
    let mut found: Vec<(String, EntRef)> = memo.even.borrow().iter()
        .filter(|&&p| p < sk.frames.len()).map(|&p| {
            let e = EntRef::frame(p);
            (called(e, &instances, map), e)
        }).collect();
    found.sort();
    found.into_iter().map(|(name, e)| {
        let (span, stmt, message) = place.said(map.site_of(e), format!(
            "`{name}` may be turned more than one way, each as near to where it is drawn, and \
             nothing says which, so a fixed rule takes one; say which way another of \
             its axes runs, as by `{name}.std.x parallel(sense: same) …`"));
        Diag::new(Code::W126, span, stmt, message)
    }).collect()
}

/// What the document calls a part, or another thing that is placed.
fn called(e: EntRef, instances: &BTreeMap<EntRef, &str>, map: &SourceMap) -> String {
    match instances.get(&e) {
        Some(&n) => crate::vocab::said_path(n).unwrap_or_else(|| n.to_string()),
        None => map.said(e).unwrap_or_else(|| crate::model::entity_name(e)),
    }
}

/// The numbers that say where the things of `group` stand, and the frames `riding` on them.
fn numbers(sk: &Sketch, group: &BTreeSet<EntRef>, riding: &[usize]) -> BTreeSet<u32> {
    let axis = |k: usize| sk.axes[k].d.into_iter().chain(sk.axes[k].a);
    let mut out: BTreeSet<u32> = group.iter().filter(|e| e.kind == EntKind::Axis)
        .flat_map(|e| axis(e.i())).collect();
    out.extend(group.iter().filter(|e| e.kind == EntKind::Point)
        .flat_map(|&e| sk.entity_params(e)));
    for &p in riding {
        let c = &sk.frames[p];
        out.extend(c.o);
        out.extend(c.axes().flat_map(|k| axis(k as usize)));
    }
    out
}

/// What stands first of things tied together, and what comes to it, each tried where the one before
/// meets no answer (`stood`).
#[derive(Clone, Copy, PartialEq)]
enum Order {
    /// What is put on nothing, and the rest each on what it is put on.
    Outwards,
    /// What is put on two not put on one another, and the rest from it.
    Forked,
    /// What is put on nothing, and all the rest come to it in one search (#1976): a point put on
    /// two parts that each leave it a freedom, too far apart for it, draws the second to it.
    /// Where several are put on nothing, none of them stands and each moves as little as it may.
    Together,
}

/// The things the statements of `scene` read put where `stood` says, from the one that stands
/// outwards, by `order`, and which of them were turned one of several ways as near.  None where they could
/// not be: not where a point more is said of than they (`Drawn::tied`) would stand by them where it
/// is seeded.
fn outwards(
    sk: &mut Sketch, memo: &PlaceMemo, scene: &Scene, order: Order,
) -> Option<BTreeSet<usize>> {
    read_in(sk.params.len());
    let Scene { reads, drawn, along, placed, seeds, .. } = scene;
    let mut forked = order == Order::Forked;
    let mut at = placed.clone();
    let mut rest = false;
    let mut unseeded: BTreeSet<EntRef> =
        drawn.unseeded.iter().map(|&p| EntRef::point(p)).collect();
    let own: Vec<&Reads> = reads.iter().collect();
    let there = scene.of.as_ref().map_or_else(There::default, |cut| There::default().of(cut));
    let mut scenes = Scenes::of(sk, there, reads);
    let ready = |r: &Reads, at: &Placed| r.through.iter().all(|&p| at.planes[p]);
    loop {
        // each thing by what is said of it alone, and of it against what stands
        loop {
            let newly = at.carried(sk, along, &scenes.normals);
            let alone: BTreeSet<u32> = own.iter()
                .filter(|r| ready(r, &at) && drawn.things(r, &at) == Things::One)
                .map(|r| r.id).collect();
            let before = at.count();
            if !alone.is_empty() {
                solve_alone(sk, memo, &mut scenes, reads, &alone, seeds, &mut at);
                unmoved(sk, seeds, &mut at, &scenes.normals);
            }
            // one placed from what stands, in part or whole, starts there
            unseeded.retain(|e| !own.iter()
                .any(|r| alone.contains(&r.id) && r.stations.contains(&e.i())));
            if !newly && at.count() == before {
                break;
            }
        }
        // points tied together and placed from what stands are found together
        let (ids, points) = tied_points(&own, drawn, &at, |r| ready(r, &at));
        if !ids.is_empty() {
            let before = at.count();
            solve_taken(sk, memo, &mut scenes, reads, &ids, seeds, &mut at);
            unmoved(sk, seeds, &mut at, &scenes.normals);
            unseeded.retain(|e| !points.contains(e));
            if at.count() > before {
                continue;
            }
        }
        // and a part raised from a point that stands with the axis between them
        let (ids, raised) = by_axis(&own, drawn, &at, |r| ready(r, &at));
        if !ids.is_empty() {
            let before = at.count();
            solve_taken(sk, memo, &mut scenes, reads, &ids, seeds, &mut at);
            unmoved(sk, seeds, &mut at, &scenes.normals);
            if at.count() > before {
                continue;
            }
        }
        let mut puts = drawn.said(sk, own.iter().copied(), &at);
        let on = Put::unseeded(&mut puts, &unseeded);
        if on.under.is_empty() {
            break;
        }
        let several = order == Order::Together && !rest && on.last().len() > 1;
        if std::mem::take(&mut rest) || several {
            // (a point drawn in a part that is one of the things moves in the part as it does)
            let read = |r: &Reads| r.pts.iter().filter(|p| !r.stations.contains(p))
                .filter(|&&p| !sk.point_held(p))
                .all(|&p| frame_of(sk, p).is_none_or(|f| at.planes[f]));
            let all: BTreeSet<u32> = own.iter()
                .filter(|r| read(r) && drawn.things(r, &at) != Things::None)
                .map(|r| r.id).collect();
            solve_taken(sk, memo, &mut scenes, reads, &all, seeds, &mut at);
            unmoved(sk, seeds, &mut at, &scenes.normals);
            for e in on.under.into_keys() {
                if e.kind == EntKind::Point && drawn.tied.contains(&e.i()) {
                    return None;
                }
                at.stand(sk, e);
            }
            continue;
        }
        rest = order == Order::Together;
        let mut forks = if forked { on.forks() } else { BTreeSet::new() };
        // and a point put on one that does not and, by what was solved above, on one that stands
        if std::mem::take(&mut forked) && forks.is_empty() {
            let tied = own.iter().filter(|r| ready(r, &at) && drawn.things(r, &at) == Things::One);
            forks.extend(tied.flat_map(|r| &r.stations).filter(|&&p| !at.points[p])
                .map(|&p| EntRef::point(p)).filter(|e| on.under[e].len() > 1));
        }
        let stands: BTreeSet<EntRef> = if !forks.is_empty() { forks } else {
            on.standing(&puts).into_iter().flatten().collect()
        };
        let ring: BTreeSet<u32> = own.iter().filter(|r| ready(r, &at)).filter(|r| {
            let things = drawn.unplaced(r, &at);
            things.len() > 1 && things.is_subset(&stands)
        }).map(|r| r.id).collect();
        if !ring.is_empty() {
            solve_taken(sk, memo, &mut scenes, reads, &ring, seeds, &mut at);
            unmoved(sk, seeds, &mut at, &scenes.normals);
        }
        // found together, they stand together
        let mut with = if stands.is_disjoint(&points) { BTreeSet::new() } else { points };
        with.extend(raised.iter().filter(|(part, _)| stands.contains(part))
            .flat_map(|(_, axes)| axes.iter().copied()));
        for e in stands.into_iter().chain(with) {
            if e.kind == EntKind::Point && drawn.tied.contains(&e.i()) {
                return None;
            }
            at.stand(sk, e);
        }
    }
    sk.seed_normals();
    // an axis turned along its line was given no place, and runs through where its frame now stands
    stand_axes(sk);
    relift(sk);
    Some(at.even)
}

/// The statements that tie points to one another, or to an axis they are on, and to nothing else
/// not placed, where something placed is said of one of them; with those that are said of one
/// alone, and the things they are said of.
fn tied_points(
    own: &[&Reads], drawn: &Drawn, at: &Placed, ready: impl Fn(&Reads) -> bool,
) -> (BTreeSet<u32>, BTreeSet<EntRef>) {
    let points = |e: &EntRef| {
        e.kind == EntKind::Point || e.kind == EntKind::Axis && at.threaded.contains_key(&e.i())
    };
    let rows: Vec<(u32, BTreeSet<EntRef>)> = own.iter().filter(|r| ready(r))
        .map(|r| (r.id, drawn.unplaced(r, at)))
        .filter(|(_, things)| !things.is_empty() && things.iter().all(points)).collect();
    let mut groups: Vec<(BTreeSet<EntRef>, BTreeSet<u32>, bool, bool)> = Vec::new();
    for (id, things) in rows {
        let (met, apart): (Vec<_>, Vec<_>) =
            groups.into_iter().partition(|(g, ..)| !g.is_disjoint(&things));
        groups = apart;
        let one = things.len() == 1;
        let mut all = (things, BTreeSet::from([id]), one, !one);
        for (things, ids, from, tied) in met {
            all.0.extend(things);
            all.1.extend(ids);
            all.2 |= from;
            all.3 |= tied;
        }
        groups.push(all);
    }
    let found = || groups.iter().filter(|(_, _, from, tied)| *from && *tied);
    (found().flat_map(|g| g.1.iter().copied()).collect(),
     found().flat_map(|g| g.0.iter().copied()).collect())
}

/// The statements that say where a part stands by an axis through a point that does
/// (`Placed::threaded`): each of the part, of the axis or of the two, nothing else of it not
/// placed; and each such part with its axes.
fn by_axis(
    own: &[&Reads], drawn: &Drawn, at: &Placed, ready: impl Fn(&Reads) -> bool,
) -> (BTreeSet<u32>, BTreeMap<EntRef, BTreeSet<EntRef>>) {
    let rows: Vec<(&Reads, BTreeSet<EntRef>)> = own.iter().filter(|r| ready(r))
        .map(|&r| (r, drawn.unplaced(r, at))).collect();
    let axes: BTreeSet<EntRef> = rows.iter()
        .filter(|(r, things)| things.len() == 1 && !r.stands.is_empty())
        .flat_map(|(_, things)| things.iter().copied())
        .filter(|e| e.kind == EntKind::Axis && at.threaded.contains_key(&e.i())).collect();
    let mut parts: BTreeMap<EntRef, BTreeSet<EntRef>> = BTreeMap::new();
    for (_, things) in &rows {
        for &p in things.iter().filter(|e| e.kind == EntKind::Frame) {
            let on: Vec<EntRef> = things.intersection(&axes).copied().collect();
            if !on.is_empty() && things.len() == on.len() + 1 {
                parts.entry(p).or_default().extend(on);
            }
        }
    }
    let ids = rows.iter().filter(|(_, things)| !things.is_empty() && parts.iter()
        .any(|(p, on)| things.iter().all(|t| t == p || on.contains(t))))
        .map(|(r, _)| r.id).collect();
    (ids, parts)
}

/// **What a solve moved by its rounding alone stands at its seed** (#1937): a part solved by itself
/// is factored dense, and each number nothing said of it moves comes back a few ulps off.  A
/// direction's zero left so is an entry of every row that reads it, and a chain of parts one block
/// of the diagnosis and not one a link (`graph::under_blocks`).
fn unmoved(sk: &mut Sketch, seeds: &[f64], at: &mut Placed, normals: &Normals) {
    let size = sk.params.iter().fold(at.rest.max(1.0), |m, p| m.max(p.value.abs()));
    for (q, (p, &seed)) in (0..).zip(sk.params.iter_mut().zip(seeds)) {
        let near = (p.value - seed).abs() <= 64.0 * f64::EPSILON * size;
        if near && p.value.to_bits() != seed.to_bits() {
            p.value = seed;
            at.stale.extend(normals.by(q));
        }
    }
}

/// Whether the statements `ids` all hold where `sk` stands.
fn met(sk: &Sketch, ids: &BTreeSet<u32>) -> bool {
    let mut part = sk.clone();
    part.keep_rows(|c| ids.contains(&c.id));
    let mut sys = crate::system::System::new(&part);
    let z = sys.z0(&part);
    sys.max_relative_residual(&z) < crate::solve::SOLVED
}

/// The taken statements solved alone: the unplaced axes and places they read free, everything
/// else held, the hidden points free to follow — their numbers written back, and placed what the
/// statements leave no freedom.  Each round starts from the `seeds`, not from where the last one
/// stopped, which for what it left free is chosen by its search.
///
/// Each that moves nothing another does is solved apart, in the part of the drawing it says
/// something of (`Scenes`), so what it costs is by how much there is to place and not by how much
/// stands already, nor by how much else is placed with it (#1986).
fn solve_taken(
    sk: &mut Sketch, memo: &PlaceMemo, scenes: &mut Scenes, reads: &[Reads],
    taken: &BTreeSet<u32>, seeds: &[f64], placed: &mut Placed,
) {
    scenes.tried.clear();
    let mut parts = scenes.apart(reads, taken, placed);
    if parts.len() > 1 || scenes.worth(reads, taken) {
        scenes.read(sk);
        parts.retain(|part| {
            let Some(done) = scenes.solved(sk, memo, reads, part, seeds, placed) else {
                return true;
            };
            scenes.settle(sk, reads, part, placed, &done);
            false
        });
    }
    // what no scene holds is solved where it stands, all of it at once
    let rest: BTreeSet<u32> = parts.into_iter().flatten().collect();
    if !rest.is_empty() {
        let done = solve_here(sk, memo, &scenes.there, reads, &rest, seeds, placed);
        scenes.settle(sk, reads, &rest, placed, &done);
    }
}

/// `solve_taken` of the statements `alone`, each of one thing, **but for those that would come to
/// what they came to the last time** (#1986): a part waiting for the one it is seated on is said
/// things of in every round, and only what says something new of it, or of what it is tied to, is
/// solved again.
fn solve_alone(
    sk: &mut Sketch, memo: &PlaceMemo, scenes: &mut Scenes, reads: &[Reads],
    alone: &BTreeSet<u32>, seeds: &[f64], placed: &mut Placed,
) {
    let fresh = scenes.fresh(reads, alone, placed);
    if fresh.is_empty() {
        return;
    }
    let mut tried = std::mem::take(&mut scenes.tried);
    tried.extend(scenes.reads(reads, &fresh).map(|r| (r.id, r.stood(placed))));
    solve_taken(sk, memo, scenes, reads, &fresh, seeds, placed);
    scenes.tried = tried;
}

/// What the statements taken came to: the numbers they moved, and those of every number that they
/// leave free.
struct Moved {
    item: BTreeSet<u32>,
    under: BTreeSet<u32>,
}

/// `solve_taken`, in the drawing `sk` is, what it leaves placed not yet said.
fn solve_here(
    sk: &mut Sketch, memo: &PlaceMemo, there: &There, reads: &[Reads], taken: &BTreeSet<u32>, seeds: &[f64],
    placed: &mut Placed,
) -> Moved {
    read_in(sk.params.len());
    let stands = sk.placed_axes();
    let mut free: BTreeSet<u32> = BTreeSet::new();
    let mut read: BTreeSet<usize> = BTreeSet::new();
    for r in reads.iter().filter(|r| taken.contains(&r.id)) {
        read.extend(&r.pts);
        free.extend(freed(sk, r, &stands).into_iter().filter(|(gate, _)| gate.open(placed))
            .map(|(_, q)| q));
    }
    for &q in &free {
        let p = &mut sk.params[q as usize];
        if !p.fixed {
            p.value = seeds[q as usize];
        }
    }
    // a plane's normal solved here is tied to its axes, which turn with it: left apart from them,
    // the plane is seeded again as they stand and what was said of its normal is lost.  Which way
    // it points is found first, alone, and the plane turned over to that side: tied to axes seeded
    // against it, it is balanced between its two answers
    unbalance(sk, reads, taken, placed, &free);
    let turned: BTreeSet<u32> = sk.charted().into_iter().filter(|&p| {
        sk.frames[p].normal.is_some_and(|n| sk.axes[n as usize].d.iter().any(|q| free.contains(q)))
    }).map(|p| p as u32).collect();
    if !turned.is_empty() {
        let alone = solve_rows(sk, memo, there, &free, &read, taken, &BTreeSet::new(), placed.size).values;
        carry_axes(sk, &alone, &said(reads, taken), &turned, placed);
        for n in turned.iter().filter_map(|&p| sk.frames[p as usize].normal) {
            for q in sk.axes[n as usize].d {
                sk.params[q as usize].value = alone[q as usize];
            }
        }
        turn_over(sk, &free, placed);
    }
    carry_by_axis(sk, memo, there, reads, taken, &read, &free, placed);
    turn_to_said(sk, reads, taken, placed, &free);
    for &p in &turned {
        for k in [sk.frames[p as usize].u as usize, sk.frames[p as usize].v as usize] {
            if !placed.axes[k] {
                free.extend(sk.axes[k].d);
                if stands[k] {
                    free.extend(sk.axes[k].a);
                }
            }
        }
    }
    let item = free;
    let Rows { values, under } =
        solve_rows(sk, memo, there, &item, &read, taken, &turned, placed.size);
    for &q in &item {
        sk.params[q as usize].value = values[q as usize];
    }
    turn_over(sk, &item, placed);
    Moved { item, under }
}

/// What the statements `own`, as they came out, have placed of `axes` and `frames`, which are all
/// that have a number among those moved.
fn settle<'a>(
    sk: &Sketch, own: impl Iterator<Item = &'a Reads>, placed: &mut Placed, done: &Moved,
    axes: &BTreeSet<usize>, frames: &BTreeSet<usize>,
) {
    let Moved { item, under } = done;
    // placed: what the statements taken leave no freedom, which is all a round reads of the
    // diagnosis — the rest of it (a conflict searched, the constraints worth removing named) took
    // seconds a round of a document of hundreds of planes
    let fixed = |ps: &[u32]| ps.iter().all(|q| !under.contains(q));
    let mut newly: BTreeSet<usize> = BTreeSet::new();
    for &k in axes {
        if !placed.axes[k] && sk.axes[k].d.iter().all(|q| item.contains(q)) && fixed(&sk.axes[k].d) {
            placed.axes[k] = true;
            newly.insert(k);
        }
    }
    for &k in axes {
        let Some(runs) = placed.threaded.get_mut(&k).filter(|runs| !**runs) else { continue };
        *runs = placed.axes[k] && sk.axes[k].a.iter().all(|q| item.contains(q))
            && fixed(&sk.axes[k].a);
    }
    for &p in own.flat_map(|r| &r.stations) {
        placed.points[p] |= fixed(&sk.entity_params(EntRef::point(p)));
    }
    // but a normal only with both its plane's axes (`Placed::held`), and a square frame's two with
    // one another: placed before them, the next round would start the rest from their seeds again
    // with nothing tying them to it (#1937)
    for c in frames.iter().filter_map(|&p| sk.frames[p].chart.as_ref()) {
        let both = placed.axes[c.u as usize] && placed.axes[c.v as usize];
        let with = c.square.then_some([c.u, c.v]).into_iter().flatten().chain(c.normal);
        for k in with.map(|k| k as usize).filter(|k| newly.contains(k)) {
            placed.axes[k] &= both;
        }
    }
    for &p in frames {
        let Some(pl) = sk.frames[p].chart.as_ref() else { continue };
        if placed.planes[p] || !placed.axes[pl.u as usize] || !placed.axes[pl.v as usize] {
            continue;
        }
        placed.planes[p] = pl.o.iter().all(|q| !item.contains(q) || !under.contains(q))
            && (held(sk, &pl.o) || pl.o.iter().all(|q| item.contains(q)));
    }
}

/// **The parts of a drawing its statements are solved in** (#1986), each found by what it reads:
/// the statements by id, and those that say where each axis is, with the drawing to take scenes of
/// once one is asked for.
struct Scenes {
    there: There,
    at: BTreeMap<u32, usize>,
    /// The numbers each statement may move, by what has to be open for it to (`Gate`), and the
    /// statements that may move each.
    moves: Vec<Vec<(Gate, u32)>>,
    moving: BTreeMap<u32, Vec<usize>>,
    /// The statements solved by `solve_alone` since anything else was, each with how much of what
    /// it reads was placed then (`Reads::stood`).
    tried: BTreeMap<u32, usize>,
    normals: Normals,
    /// The axes each number is one of, and the frames over each axis or standing by each number.
    axes: BTreeMap<u32, Vec<usize>>,
    over: BTreeMap<usize, Vec<usize>>,
    standing: BTreeMap<u32, Vec<usize>>,
    saying: BTreeMap<usize, Vec<usize>>,
    /// The drawing to take scenes of, once read (`Scenes::read`), and whether it has any.
    from: Option<Option<Excerpts>>,
    rows: BTreeMap<u32, usize>,
}

/// What a number a statement reads is solved for with: a way or a plane or a point not placed yet,
/// or the place of an axis, which is found again whenever it is read.
#[derive(Clone, Copy)]
enum Gate {
    Axis(usize),
    Plane(usize),
    Point(usize),
    Runs(usize),
    Always,
}

impl Gate {
    fn open(self, placed: &Placed) -> bool {
        match self {
            Gate::Axis(k) => !placed.axes[k],
            Gate::Plane(p) => !placed.planes[p],
            Gate::Point(p) => !placed.points[p],
            Gate::Runs(k) => placed.threaded.get(&k) != Some(&true),
            Gate::Always => true,
        }
    }
}

/// The numbers statement `r` is solved for, each where its gate is open (`solve_here`), `stands`
/// the axes whose place the drawing says (`Sketch::placed_axes`).
fn freed(sk: &Sketch, r: &Reads, stands: &[bool]) -> Vec<(Gate, u32)> {
    let mut out: Vec<(Gate, u32)> = Vec::new();
    for &k in &r.axes {
        out.extend(sk.axes[k].d.map(|q| (Gate::Axis(k), q)));
        // where an axis stands follows what is solved whatever placed its direction (a line it is
        // held along, say): a plane's axes pass through its origin
        if stands[k] {
            out.extend(sk.axes[k].a.map(|q| (Gate::Runs(k), q)));
        }
    }
    for &p in &r.stations {
        out.extend(sk.entity_params(EntRef::point(p)).into_iter().map(|q| (Gate::Point(p), q)));
    }
    for &p in &r.planes {
        out.extend(sk.frames[p].o.map(|q| (Gate::Plane(p), q)));
    }
    out
}

/// The numbers each of `reads` may move: those it is solved for (`freed`), and with an axis those
/// of every frame over it, which turns with it.
fn moves(
    sk: &Sketch, reads: &[Reads], over: &BTreeMap<usize, Vec<usize>>,
) -> Vec<Vec<(Gate, u32)>> {
    let stands = sk.placed_axes();
    let derived = sk.derived_from();
    reads.iter().map(|r| {
        let mut out = freed(sk, r, &stands);
        for &k in &r.axes {
            let with = over.get(&k).into_iter().flatten()
                .filter_map(|&p| sk.frames[p].chart.as_ref())
                .flat_map(|c| c.axes()).map(|k| k as usize);
            out.extend(with.flat_map(|a| sk.axes[a].d).map(|q| (Gate::Axis(k), q)));
        }
        for l in r.pts.iter().filter(|&&p| sk.lifted_off(p)).filter_map(|&p| sk.lift_of(p)) {
            out.extend(sk.lifts[l].x.map(|q| (Gate::Always, q)));
        }
        // (one worked out from others moves as they do)
        out.into_iter().flat_map(|(gate, q)| {
            let from = derived.get(&q).cloned().unwrap_or_else(|| vec![q]);
            from.into_iter().map(move |q| (gate, q))
        }).filter(|&(_, q)| !sk.params[q as usize].fixed).collect()
    }).collect()
}

impl Scenes {
    /// For statements fewer than this, and for a share of more than one in this many, the drawing
    /// is the scene: there is nothing to save.
    const FEW: usize = 64;
    const SHARE: usize = 4;

    fn of(sk: &Sketch, there: There, reads: &[Reads]) -> Scenes {
        let over = super::entities::frames_on(sk);
        let (mut axes, mut standing) =
            (BTreeMap::<u32, Vec<usize>>::new(), BTreeMap::<u32, Vec<usize>>::new());
        for (k, r) in sk.axes.iter().enumerate() {
            for q in r.d.into_iter().chain(r.a) {
                axes.entry(q).or_default().push(k);
            }
        }
        for (p, c) in sk.frames.iter().enumerate().filter_map(|(p, f)| Some((p, f.chart.as_ref()?)))
        {
            for q in c.o {
                standing.entry(q).or_default().push(p);
            }
        }
        let moves = moves(sk, reads, &over);
        let mut moving: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
        for (i, of) in moves.iter().enumerate() {
            for &(_, q) in of {
                let by = moving.entry(q).or_default();
                if by.last() != Some(&i) {
                    by.push(i);
                }
            }
        }
        let mut saying: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for (i, r) in reads.iter().enumerate() {
            for &k in &r.stands {
                saying.entry(k).or_default().push(i);
            }
        }
        Scenes {
            there, at: reads.iter().enumerate().map(|(i, r)| (r.id, i)).collect(), saying,
            from: None, rows: BTreeMap::new(), moves, moving,
            tried: BTreeMap::new(), normals: Normals::of(sk), axes, over, standing,
        }
    }

    /// Those of `alone` not tried as things stand, and all of it that a number they may move ties
    /// to one of them.
    fn fresh(&self, reads: &[Reads], alone: &BTreeSet<u32>, placed: &Placed) -> BTreeSet<u32> {
        let next: Vec<usize> = alone.iter().map(|id| self.at[id])
            .filter(|&i| self.tried.get(&reads[i].id) != Some(&reads[i].stood(placed))).collect();
        self.tied(reads, alone, placed, next, &mut BTreeSet::new())
    }

    /// The statements `next` and all those of `of` that a number they may move ties to them; `seen`
    /// the numbers asked of already.
    fn tied(
        &self, reads: &[Reads], of: &BTreeSet<u32>, placed: &Placed, mut next: Vec<usize>,
        seen: &mut BTreeSet<u32>,
    ) -> BTreeSet<u32> {
        let mut tied: BTreeSet<u32> = next.iter().map(|&i| reads[i].id).collect();
        while let Some(i) = next.pop() {
            for &(_, q) in self.moves[i].iter().filter(|(gate, _)| gate.open(placed)) {
                if !seen.insert(q) {
                    continue;
                }
                for &j in &self.moving[&q] {
                    if of.contains(&reads[j].id) && tied.insert(reads[j].id) {
                        next.push(j);
                    }
                }
            }
        }
        tied
    }

    /// `taken` in the parts no number ties to one another, in the order of the last of each.
    fn apart(
        &self, reads: &[Reads], taken: &BTreeSet<u32>, placed: &Placed,
    ) -> Vec<BTreeSet<u32>> {
        if reads.len() < Scenes::FEW {
            return vec![taken.clone()];
        }
        let (mut left, mut seen) = (taken.clone(), BTreeSet::new());
        let mut parts: Vec<(usize, BTreeSet<u32>)> = Vec::new();
        while let Some(&id) = left.first() {
            let part = self.tied(reads, &left, placed, vec![self.at[&id]], &mut seen);
            for id in &part {
                left.remove(id);
            }
            // (what moves nothing comes to nothing)
            if part.iter().any(|id| self.moves[self.at[id]].iter().any(|(g, _)| g.open(placed))) {
                parts.push((part.iter().map(|id| self.at[id]).max().unwrap_or(0), part));
            }
        }
        parts.sort_by_key(|(last, _)| *last);
        parts.into_iter().map(|(_, part)| part).collect()
    }

    /// Whether `taken` is few enough of `reads` for a scene of them to save anything.
    fn worth(&self, reads: &[Reads], taken: &BTreeSet<u32>) -> bool {
        reads.len() >= Scenes::FEW && taken.len() * Scenes::SHARE <= reads.len()
    }

    /// The drawing read as it stands, for what is solved in scenes of it next.
    fn read(&mut self, sk: &Sketch) {
        match &mut self.from {
            None => {
                self.rows = sk.constraints.iter().enumerate().map(|(i, c)| (c.id, i)).collect();
                self.from = Some(Excerpts::scenes(sk));
            }
            Some(from) => from.iter_mut().for_each(|from| from.sync(sk)),
        }
    }

    /// What `taken` came to placed (`settle`), and the normals it turned to be seeded again.
    fn settle(
        &self, sk: &Sketch, reads: &[Reads], taken: &BTreeSet<u32>, placed: &mut Placed,
        done: &Moved,
    ) {
        placed.stale.extend(done.item.iter().flat_map(|&q| self.normals.by(q)));
        let axes: BTreeSet<usize> =
            done.item.iter().filter_map(|q| self.axes.get(q)).flatten().copied().collect();
        let frames: BTreeSet<usize> = axes.iter().filter_map(|k| self.over.get(k))
            .chain(done.item.iter().filter_map(|q| self.standing.get(q))).flatten().copied()
            .collect();
        settle(sk, self.reads(reads, taken), placed, done, &axes, &frames);
    }

    /// The statements that say where axis `k` is, by their places among them all.
    fn saying(&self, k: usize) -> impl Iterator<Item = usize> + '_ {
        self.saying.get(&k).into_iter().flatten().copied()
    }

    /// The statements `taken` of `reads`, in any order.
    fn reads<'a>(
        &'a self, reads: &'a [Reads], taken: &'a BTreeSet<u32>,
    ) -> impl Iterator<Item = &'a Reads> + 'a {
        taken.iter().filter_map(|id| self.at.get(id)).map(|&i| &reads[i])
    }

    /// What `solve_here` comes to, in the scene of the statements `taken` alone, and written to the
    /// drawing; `None` where that is most of it, or no scene says what they read.
    fn solved(
        &mut self, sk: &mut Sketch, memo: &PlaceMemo, reads: &[Reads], taken: &BTreeSet<u32>,
        seeds: &[f64], placed: &mut Placed,
    ) -> Option<Moved> {
        if !self.worth(reads, taken) {
            return None;
        }
        let from = self.from.as_ref()?.as_ref()?;
        let rows: Vec<usize> =
            taken.iter().filter_map(|id| self.rows.get(id)).copied().collect();
        let cut = from.scene(sk, &rows, &[], |k| !placed.axes[k])?;
        let of: Vec<&Reads> = self.reads(reads, taken).collect();
        let of = of.into_iter().map(|r| r.here(&cut)).collect::<Option<Vec<Reads>>>()?;
        let ids: BTreeSet<u32> = of.iter().map(|r| r.id).collect();
        let (mut here, starts) = (placed.here(&cut, 0.0), seeds_here(seeds, &cut));
        let mut part = cut.sk.clone();
        let done = solve_here(&mut part, memo, &self.there.of(&cut), &of, &ids, &starts, &mut here);
        // (which way one may be turned is said by statements that are not taken too)
        if here.asked {
            return None;
        }
        let from = self.from.as_mut()?.as_mut()?;
        for (&q, p) in cut.params.iter().zip(&part.params) {
            if sk.params[q as usize].value.to_bits() != p.value.to_bits() {
                from.set(sk, q, p.value);
            }
        }
        placed.even.extend(here.even.iter().map(|&p| cut.of[&EntKind::Frame][p] as usize));
        let there = |qs: &BTreeSet<u32>| -> BTreeSet<u32> {
            qs.iter().filter_map(|&q| cut.params.get(q as usize)).copied().collect()
        };
        Some(Moved { item: there(&done.item), under: there(&done.under) })
    }
}

/// `seeds` as an excerpt numbers them: of what it holds alone, where that is.
fn seeds_here(seeds: &[f64], cut: &Excerpt) -> Vec<f64> {
    cut.params.iter().map(|&q| seeds[q as usize])
        .chain(cut.sk.params[cut.params.len()..].iter().map(|p| p.value)).collect()
}

/// What `solve_rows` came to: every number of the drawing, and those left free to move.
struct Rows {
    values: Vec<f64>,
    under: BTreeSet<u32>,
}

/// The statements `taken` of `sk` solved alone (`solve_apart`), the numbers `free` to move, and the
/// hidden points of the points `read` with them, which follow their planes; the planes `turned` keep
/// the rows that tie their normal to their axes.  `sk` is left as it was: it is read with these rows
/// in place of its own, and no copy is made of it, which a drawing of many parts seated each on the
/// last would pay for at every one (#1986).
fn solve_rows(
    sk: &mut Sketch, memo: &PlaceMemo, there: &There, free: &BTreeSet<u32>, read: &BTreeSet<usize>,
    taken: &BTreeSet<u32>, turned: &BTreeSet<u32>, size: f64,
) -> Rows {
    let mut free = free.clone();
    for l in &sk.lifts {
        if sk.lifted_off(l.point as usize) && read.contains(&(l.point as usize)) {
            free.extend(l.x);
        }
    }
    let was: Vec<(f64, bool, f64)> =
        sk.params.iter().map(|q| (q.value, q.fixed, q.scale)).collect();
    for (i, q) in sk.params.iter_mut().enumerate() {
        q.fixed = q.fixed || !free.contains(&(i as u32));
    }
    // an axis's own rows go with its own numbers: its unit row with a direction solved here,
    // its foot row with a place
    let any_free = |ps: &[u32; 3]| ps.iter().any(|q| free.contains(q));
    let rows = sk.kept_rows(|c| {
        taken.contains(&c.id)
            || match c.kind {
                CKind::Perpendicular3 | CKind::PerpendicularAbout => {
                    matches!(c.origin, Origin::Intrinsic(Owner::Normal(p)) if turned.contains(&p))
                }
                CKind::Lift | CKind::ChartLift => read.contains(&c.args[0].ent().i()),
                CKind::AxisUnit => any_free(&sk.axes[c.args[0].ent().i()].d),
                CKind::AxisFoot => any_free(&sk.axes[c.args[0].ent().i()].a),
                _ => false,
            }
    });
    // (what the drawing remembers is of its own rows)
    let own = std::mem::replace(&mut sk.constraints, rows);
    let caches = std::mem::take(&mut sk.caches);
    let under = solve_apart(sk, memo, there, size);
    sk.constraints = own;
    sk.caches = caches;
    let values = sk.params.iter().map(|q| q.value).collect();
    for (q, (value, fixed, scale)) in sk.params.iter_mut().zip(was) {
        (q.value, q.fixed, q.scale) = (value, fixed, scale);
    }
    Rows { values, under }
}

/// **The rows of `part` solved, each independent part of them alone** (#61): what the free numbers
/// tie together is one part, and nothing it comes to is another's.  Together they would share one
/// search, which a part whose statements disagree at the seeds stalls for all of them, and one null
/// space, whose basis mixes them, so a motion of one is read as held by another; and where either
/// falls is the order of the rows.  The numbers left free to move, of every part.
///
/// **What places a part weighs its directions by the `size` of the whole drawing** (#1976).  A step
/// shares a move out between turning and moving by the length one unit of a direction carries a far
/// point (`Param::scale`), and an axis takes the size the drawing has come to where it is built:
/// what the document happens to say above it, so a part its mates left a freedom stood by the order
/// of the statements.
fn solve_apart(
    part: &mut Sketch, memo: &PlaceMemo, there: &There, size: f64,
) -> BTreeSet<u32> {
    let mut under: BTreeSet<u32> =
        (0..part.params.len() as u32).filter(|&q| !part.params[q as usize].fixed).collect();
    let free: Vec<BTreeSet<u32>> = part.constraints.iter().map(|c| {
        // (a row carried for the place it gives an axis is every part's, and solved in none)
        if c.carried { return BTreeSet::new() }
        crate::boundary::columns(part, c).into_iter().filter(|q| under.contains(q)).collect()
    }).collect();
    // the independent parts of the rows, each by the numbers it moves and its rows
    let parts = joined(&free);
    let rows = std::mem::take(&mut part.constraints);
    let directions: BTreeSet<u32> = part.axes.iter().flat_map(|r| r.d).collect();
    let of_parts: BTreeSet<u32> = part.frames.iter().filter_map(|f| f.chart.as_ref())
        .filter(|c| c.square)
        .flat_map(|c| [Some(c.u), Some(c.v), c.normal].into_iter().flatten())
        .flat_map(|r| part.axes[r as usize].d).collect();
    for q in &under {
        part.params[*q as usize].fixed = true;
    }
    let mut from = Excerpts::new(part, &rows);
    // the drawing one is solved in that no excerpt holds, as the last solved so left it
    let mut whole: Option<Sketch> = None;
    for (own, of) in &parts {
        if !own.is_disjoint(&of_parts) {
            for &q in own.intersection(&directions) {
                part.params[q as usize].scale = size;
            }
        }
        for &q in own {
            part.params[q as usize].fixed = false;
        }
        let alone = from.as_ref().and_then(|from| from.of(part, &rows, of, own));
        let moves = match (alone, &mut from) {
            (Some(alone), Some(from)) => {
                let done = memo.solved(alone, there);
                from.write(part, &done.values);
                done.moves
            }
            // one that reads what no excerpt holds is solved where it stands
            _ => {
                let whole = whole.get_or_insert_with(|| part.clone());
                whole.params.clone_from(&part.params);
                let mut of = of.iter().peekable();
                whole.constraints = rows.iter().enumerate()
                    .filter(|(i, c)| of.next_if(|k| *k == i).is_some() || c.carried)
                    .map(|(_, c)| c.clone()).collect();
                let (_, moves) = solve_part(whole);
                for (q, found) in part.params.iter_mut().zip(&whole.params) {
                    q.value = found.value;
                }
                for &q in own {
                    part.params[q as usize].fixed = true;
                }
                from = Excerpts::new(part, &rows);
                moves
            }
        };
        for &q in own {
            part.params[q as usize].fixed = true;
            if !moves.contains(&q) {
                under.remove(&q);
            }
        }
    }
    under
}

/// The rows of `part` solved from where they lean (`lean`): whether they hold, and the numbers
/// left free to move.
fn solve_part(part: &mut Sketch) -> (bool, BTreeSet<u32>) {
    SOLVED.with(|n| {
        let was = n.get();
        n.set(PartsSolved {
            parts: was.parts + 1, numbers: was.numbers + part.params.len(), ..was
        });
    });
    lean(part);
    let holds = crate::solve::solve(part, crate::solve::SolveOpts::default()).success;
    (holds, crate::diagnose::movable(part, crate::diagnose::NUMERIC_MAX).into_iter().collect())
}

thread_local! {
    static SOLVED: std::cell::Cell<PartsSolved> =
        const { std::cell::Cell::new(PartsSolved { placings: 0, parts: 0, numbers: 0, read: 0 }) };
}

/// The independent parts solved to place planes (`parts_solved`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PartsSolved {
    /// How many times the planes of a drawing were placed from an input they were not placed from
    /// before (`PlaceMemo`).
    pub placings: usize,
    pub parts: usize,
    /// How many numbers the drawings they were solved in have, together: what the solves cost.
    pub numbers: usize,
    /// How many numbers the drawings their statements were read in have, together: what finding
    /// each and taking it out costs, whether it is then solved or remembered.
    pub read: usize,
}

/// A drawing of this many numbers read for what is to be solved in it.
fn read_in(numbers: usize) {
    SOLVED.with(|n| n.set(PartsSolved { read: n.get().read + numbers, ..n.get() }));
}

/// What has been solved on this thread to place the planes of drawings (`solve_part`): what a test
/// of how the work grows, and of what is solved again, counts.
pub fn parts_solved() -> PartsSolved {
    SOLVED.with(|n| n.get())
}

/// **An axis seeded square to what it is stated to run along leans toward it**, where that is held
/// or stands already: an unsensed `parallel` reads the sine of the angle between the two, whose
/// slope is nil at a right angle, so a part mated a quarter turn from where it is seeded would stay
/// there, its rows at rest and not holding.  Which way it turns no statement says: toward what it
/// is to run along.  **And one seeded along what it is stated to be square to leans off it**, the
/// cosine of the two having no slope there either: a circle's own axis, seeded in the plane the
/// circle comes to lie in.
fn lean(part: &mut Sketch) {
    use crate::space::{add, dot, norm, normalised, scale, sub};
    /// The cosine under which two directions are square, or the sine under which they run along one
    /// another, and how far one is leant.
    const SQUARE: f64 = 1e-6;
    const LEAN: f64 = 0.1;
    let free = |sk: &Sketch, e: EntRef| match e.kind {
        EntKind::Axis => sk.axes[e.i()].d.iter().any(|&q| !sk.params[q as usize].fixed),
        _ => false,
    };
    let runs: Vec<(bool, [EntRef; 2])> = part.constraints.iter()
        .filter(|c| c.acts() && (along_either_way(c) || c.kind == CKind::Perpendicular3))
        .map(|c| (c.kind == CKind::Parallel3, [c.args[0].ent(), c.args[1].ent()])).collect();
    for (along_it, [a, b]) in runs {
        let (e, to) = match (free(part, a), free(part, b)) {
            (true, false) => (a, b),
            (false, true) => (b, a),
            _ => continue,
        };
        let (Some(d), Some(to)) = (direction(part, e), direction(part, to)) else { continue };
        let cos = dot(d, to);
        let to = match along_it {
            true if cos.abs() < SQUARE => to,
            // off it toward the axis of space it runs least along
            false if norm(sub(d, scale(to, cos))) < SQUARE => least_along(to),
            _ => continue,
        };
        let Some(d) = normalised(add(d, scale(to, LEAN))) else { continue };
        for (q, v) in part.axes[e.i()].d.into_iter().zip(d) {
            let q = &mut part.params[q as usize];
            if !q.fixed {
                q.value = v;
            }
        }
    }
}

/// Whether `c` says two things run along one another, and not which of the two ways.
fn along_either_way(c: &crate::constraints::Constraint) -> bool {
    c.kind == CKind::Parallel3 && c.side().is_none()
}

/// The axis of space that `to` runs least along, the first of them: which way something said to be
/// square to it leans off it.
fn least_along(to: [f64; 3]) -> [f64; 3] {
    let k = (0..3).fold(0, |k, i| if to[i].abs() < to[k].abs() { i } else { k });
    [0, 1, 2].map(|i| f64::from(i == k))
}

/// The way an axis or a line in space runs.
fn direction(sk: &Sketch, e: EntRef) -> Option<[f64; 3]> {
    use crate::space::{normalised, sub};
    match e.kind {
        EntKind::Axis => normalised(sk.axes[e.i()].d.map(|q| sk.params[q as usize].value)),
        EntKind::Line => {
            let l = &sk.lines[e.i()];
            normalised(sub(sk.lifted(l.p2 as usize), sk.lifted(l.p1 as usize)))
        }
        _ => None,
    }
}

/// The axes the document says something of in the statements `taken`, by name.
fn said(reads: &[Reads], taken: &BTreeSet<u32>) -> BTreeSet<usize> {
    reads.iter().filter(|r| r.stated && taken.contains(&r.id))
        .flat_map(|r| r.puts.iter().flat_map(|(axes, ..)| axes.iter().copied())).collect()
}

/// **Each plane of `turned` with both its axes free carried round with its normal**, by the least
/// turn that takes `u × v` onto where the normal runs found `alone`, and about it to where one of
/// them runs, where that is `said` (#1937): left where they were seeded, an axis the normal had
/// turned onto stood balanced between two ways off it, and which it took was the rounding's.  A
/// normal turned right round says no least turn, and is `turn_over`'s.
fn carry_axes(
    sk: &mut Sketch, alone: &[f64], said: &BTreeSet<usize>, turned: &BTreeSet<u32>,
    placed: &Placed,
) {
    use crate::space::{cross, dot, normalised};
    for &p in turned {
        let pl = &sk.frames[p as usize];
        let Some(n) = pl.normal else { continue };
        let axes = [pl.u as usize, pl.v as usize];
        if axes.into_iter().any(|r| !loose(sk, r, placed)) {
            continue;
        }
        let d = |sk: &Sketch, r: usize| sk.axes[r].d.map(|q| sk.params[q as usize].value);
        let found = |sk: &Sketch, r: usize| sk.axes[r].d.map(|q| alone[q as usize]);
        let Some(to) = normalised(found(sk, n as usize)) else { continue };
        let carried = carry(sk, cross(d(sk, axes[0]), d(sk, axes[1])), to, &axes);
        let Some(&r) = axes.iter().find(|r| carried && said.contains(r)) else { continue };
        let (from, onto) = (d(sk, r), found(sk, r));
        // by the turn about the normal from the one to the other, its sine and its cosine
        let sine = dot(to, cross(from, onto));
        let cosine = dot(from, onto) - dot(from, to) * dot(onto, to);
        let size = (sine * sine + cosine * cosine).sqrt();
        if size > 1e-9 {
            turn(sk, to, sine / size, cosine / size, &axes);
        }
    }
}

/// **A square frame said to run one way along one of its axes alone carried round with it**, as
/// `carry_axes` carries one with its normal (#1937): which way that axis runs is found first, by
/// what is said of it and without the row that holds the two square.
fn carry_by_axis(
    sk: &mut Sketch, memo: &PlaceMemo, there: &There, reads: &[Reads], taken: &BTreeSet<u32>,
    read: &BTreeSet<usize>, free: &BTreeSet<u32>, placed: &Placed,
) {
    let said = said(reads, taken);
    let by: Vec<(usize, usize)> = sk.charted().into_iter().filter_map(|p| {
        let pl = &sk.frames[p];
        let (u, v) = (pl.u as usize, pl.v as usize);
        let open = pl.square && [u, v].into_iter()
            .all(|r| loose(sk, r, placed) && sk.axes[r].d.iter().all(|q| free.contains(q)));
        let n = pl.normal.is_some_and(|n| said.contains(&(n as usize)));
        let by_u = said.contains(&u);
        (open && !n && by_u != said.contains(&v)).then_some(if by_u { (u, v) } else { (v, u) })
    }).collect();
    if by.is_empty() {
        return;
    }
    let stated =
        reads.iter().filter(|r| r.stated && taken.contains(&r.id)).map(|r| r.id).collect();
    let alone = solve_rows(sk, memo, there, free, read, &stated, &BTreeSet::new(), placed.size).values;
    for (r, other) in by {
        let to = sk.axes[r].d.map(|q| alone[q as usize]);
        carry(sk, sk.axes[r].d.map(|q| sk.params[q as usize].value), to, &[r, other]);
    }
}

/// What the statements `taken` say of the directions of one square frame and of no other thing not
/// placed, read at any turn of the frame (#1976).
struct Said<'a> {
    ids: BTreeSet<u32>,
    part: &'a mut Sketch,
    sys: crate::system::System,
    axes: &'a [usize],
    from: Vec<[f64; 3]>,
}

/// Half the step a turn's derivative is read over, and how nearly what is said is met where it is:
/// well inside what a solve is (`solve::SOLVED`), as a turn is taken only to where it is exact.
const TURN_STEP: f64 = 1e-5;
const TURN_MET: f64 = 1e-9;
/// Two turns this close are one, and two this nearly as far are as near.
const TURN_ALIKE: f64 = 1e-7;

impl<'a> Said<'a> {
    /// The statements that say something of those of `axes` that `of` names and of nothing else not
    /// placed.
    fn ids(
        reads: &[Reads], taken: &BTreeSet<u32>, placed: &Placed, of: &[usize],
    ) -> BTreeSet<u32> {
        reads.iter().filter(|r| {
            let mut open = r.axes.iter().filter(|&&k| !placed.axes[k]).peekable();
            r.stated && r.turns && taken.contains(&r.id)
                && r.planes.iter().all(|&p| placed.planes[p])
                && open.peek().is_some() && open.all(|k| of.contains(k))
        }).map(|r| r.id).collect()
    }

    /// What the statements `ids` say of `axes`, read in `part`: the drawing without its statements,
    /// copied once for all that is read of it.
    fn by(
        sk: &Sketch, part: &'a mut Option<Sketch>, ids: BTreeSet<u32>, axes: &'a [usize],
    ) -> Said<'a> {
        let part = part.get_or_insert_with(|| {
            let mut part = sk.clone();
            part.constraints.clear();
            part
        });
        for (p, q) in part.params.iter_mut().zip(&sk.params) {
            (p.value, p.fixed) = (q.value, true);
        }
        for q in axes.iter().flat_map(|&r| sk.axes[r].d) {
            part.params[q as usize].fixed = false;
        }
        part.constraints = sk.constraints.iter().filter(|c| ids.contains(&c.id)).cloned().collect();
        let sys = crate::system::System::new(part);
        let from = axes.iter()
            .map(|&r| sk.axes[r].d.map(|q| sk.params[q as usize].value)).collect();
        Said { ids, part, sys, axes, from }
    }

    /// The residuals of what is said with the frame turned by `by` about the unit `k`, and whether
    /// it is met.
    fn at(&mut self, k: [f64; 3], by: f64) -> (Vec<f64>, bool) {
        for (&r, &d) in self.axes.iter().zip(&self.from) {
            for (q, v) in self.part.axes[r].d.into_iter().zip(d) {
                self.part.params[q as usize].value = v;
            }
        }
        if by != 0.0 {
            turn(self.part, k, by.dsin(), by.dcos(), self.axes);
        }
        let z = self.sys.z0(self.part);
        (self.sys.residuals(&z), self.sys.max_relative_residual(&z) < TURN_MET)
    }

    /// How fast the residuals change as the frame is turned about `k` from `by`.
    fn rate(&mut self, k: [f64; 3], by: f64) -> Vec<f64> {
        let (b, a) = (self.at(k, by + TURN_STEP).0, self.at(k, by - TURN_STEP).0);
        b.iter().zip(&a).map(|(b, a)| (b - a) / (2.0 * TURN_STEP)).collect()
    }

    /// How far the frame turned by `by` about `k` stands the way it leans (`leans`): the way of
    /// what it is said only to run along, and off what it is said to be square to.
    fn toward(&mut self, k: [f64; 3], by: f64) -> [f64; 2] {
        self.at(k, by);
        [true, false].map(|along| {
            self.part.constraints.iter().filter(|c| along_either_way(c) == along)
                .filter_map(|c| leans(self.part, c, self.axes))
                .map(|(d, to, _)| crate::space::dot(d, to)).sum()
        })
    }

    /// The least turn about `k` that meets what is said, and whether another is as near and
    /// nothing the document says is between them.  Of two as near it is the one that runs the way
    /// of what it is said only to run along, which the document has run that way; else the one
    /// that stands the way the frame leans, and the right-handed one where that is between the
    /// two: none of them goes by the order of the statements or by a name.
    fn least(&mut self, k: [f64; 3]) -> Option<(f64, bool)> {
        use std::f64::consts::{PI, TAU};
        const STEPS: usize = 180;
        let sum = |r: &[f64]| r.iter().map(|v| v * v).sum::<f64>();
        let off: Vec<f64> = (0..STEPS)
            .map(|i| sum(&self.at(k, (i as f64 - STEPS as f64 / 2.0) * TAU / STEPS as f64).0))
            .collect();
        let mut met: Vec<f64> = Vec::new();
        for i in 0..STEPS {
            let (a, b) = (off[(i + STEPS - 1) % STEPS], off[(i + 1) % STEPS]);
            if !(off[i] <= a && off[i] <= b) {
                continue;
            }
            let mut by = (i as f64 - STEPS as f64 / 2.0) * TAU / STEPS as f64;
            for _ in 0..20 {
                let (r, rate) = (self.at(k, by).0, self.rate(k, by));
                let size = sum(&rate);
                if size < 1e-24 {
                    break;
                }
                let step = r.iter().zip(&rate).map(|(r, d)| r * d).sum::<f64>() / size;
                by -= step;
                if step.abs() < 1e-15 {
                    break;
                }
            }
            by -= TAU * (by / TAU).round();
            if by < TURN_ALIKE - PI {
                by += TAU;
            }
            if self.at(k, by).1 && !met.iter().any(|m| (m - by).abs() < TURN_ALIKE) {
                met.push(by);
            }
        }
        let least = met.iter().fold(f64::INFINITY, |m, by| m.min(by.abs()));
        let near: Vec<f64> =
            met.into_iter().filter(|by| by.abs() - least < TURN_ALIKE).collect();
        let near: Vec<(f64, [f64; 2])> =
            near.into_iter().map(|by| (by, self.toward(k, by))).collect();
        let apart = |a: f64, b: f64| (a - b).abs() > 1e-9;
        let &(by, [along, _]) = near.iter().reduce(|a, b| {
            let further = match (a.1, b.1) {
                ([x, _], [y, _]) if apart(x, y) => x > y,
                ([_, x], [_, y]) if apart(x, y) => x > y,
                _ => a.0 > b.0,
            };
            if further { a } else { b }
        })?;
        Some((by, near.iter().filter(|(_, [other, _])| !apart(along, *other)).count() > 1))
    }
}

/// The one of `axes` that `c` says something of, as it now runs; the way `lean` would take it,
/// toward what it is said only to run along, and toward the first axis of space that what it is
/// said to be square to, or at an angle to, runs least along; and whether `c` has no slope there,
/// so that no search would leave it.
fn leans(
    sk: &Sketch, c: &crate::constraints::Constraint, axes: &[usize],
) -> Option<([f64; 3], [f64; 3], bool)> {
    use crate::space::{cross, dot, norm};
    const BALANCED: f64 = 1e-6;
    let own = |e: EntRef| e.kind == EntKind::Axis && axes.contains(&e.i());
    let of: Vec<EntRef> = c.entities().into_iter()
        .filter(|e| matches!(e.kind, EntKind::Axis | EntKind::Line)).collect();
    let (e, to) = match of[..] {
        [a, b] if own(a) && !own(b) => (a, b),
        [a, b] if own(b) && !own(a) => (b, a),
        _ => return None,
    };
    let (d, to) = (direction(sk, e)?, direction(sk, to)?);
    match c.kind {
        _ if along_either_way(c) => Some((d, to, dot(d, to).abs() < BALANCED)),
        CKind::Parallel3 => None,
        _ => Some((d, least_along(to), norm(cross(d, to)) < BALANCED)),
    }
}

/// The square frames the document says a direction of in `taken`, each with its axes, x, y and z,
/// all of them still to be turned.
fn to_turn(
    sk: &Sketch, reads: &[Reads], taken: &BTreeSet<u32>, placed: &Placed, free: &BTreeSet<u32>,
) -> Vec<(usize, Vec<usize>)> {
    let said = said(reads, taken);
    sk.charted().into_iter().filter_map(|p| {
        let c = &sk.frames[p];
        let axes: Vec<usize> =
            [Some(c.u), Some(c.v), c.normal].into_iter().flatten().map(|k| k as usize).collect();
        let open = c.square && stands_at(sk, p) == p && axes.iter().any(|k| said.contains(k))
            && [c.u, c.v].into_iter().all(|k| {
                let k = k as usize;
                loose(sk, k, placed) && sk.axes[k].d.iter().all(|q| free.contains(q))
                    || c.normal.is_some_and(|n| sk.axes[n as usize].d.iter()
                        .all(|q| free.contains(q))) && loose(sk, k, placed)
            });
        open.then_some((p, axes))
    }).collect()
}

/// **A direction said to run where every way to it is as near turned one of them** (#1976): `z`
/// square to what it runs along stands at the top of what its row measures, where no turn is
/// downhill, and which way a search left it was the rounding's.  The frame is turned the way the
/// direction leans (`leans`) to where it is said to run, which `lean` only starts it on: the
/// frame's other axes go round with it.
fn unbalance(
    sk: &mut Sketch, reads: &[Reads], taken: &BTreeSet<u32>, placed: &mut Placed,
    free: &BTreeSet<u32>,
) {
    use crate::space::{cross, normalised};
    let mut part = None;
    for (p, axes) in to_turn(sk, reads, taken, placed, free) {
        for &k in &axes {
            let ids = Said::ids(reads, taken, placed, &[k]);
            // the turn that takes it the way it leans, else the one that takes it square to that
            let leans = sk.constraints.iter().filter(|c| ids.contains(&c.id))
                .filter_map(|c| leans(sk, c, &axes)).filter(|(_, _, balanced)| *balanced)
                .filter_map(|(d, to, _)| Some((to, normalised(cross(d, to))?)))
                .min_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            if leans.is_none() {
                continue;
            }
            let mut said = Said::by(sk, &mut part, ids, &axes);
            let own: Vec<[f64; 3]> = said.from.clone();
            let (off, met) = said.at(own[0], 0.0);
            let size = off.iter().map(|r| r * r).sum::<f64>();
            let flat = |rate: Vec<f64>| {
                off.iter().zip(&rate).map(|(r, d)| r * d).sum::<f64>().abs() < 1e-9 * size.sqrt()
            };
            if met || !own.iter().all(|&a| flat(said.rate(a, 0.0))) {
                continue;
            }
            let turn = leans.into_iter().flat_map(|(to, about)| [about, to])
                .find_map(|a| Some((a, said.least(a)?)));
            let Some((a, (by, even))) = turn else { continue };
            placed.asked |= even;
            if even && !settled_by_more(sk, reads, placed, p, &axes, &said.ids, (a, by)) {
                placed.even.insert(p);
            }
            turn_frame(sk, a, by, &axes);
        }
    }
}

/// **A frame one of whose axes runs where it is said to, turned about it to where the others are**
/// (#1976): by the least turn that meets what is said of them, in place of a search that shares it
/// out among all the frame's numbers.  Two as near are the two ways round of an axis said to be
/// square to a line alone, which the search stood balanced between, and one is taken as
/// `Said::least` says.
fn turn_to_said(
    sk: &mut Sketch, reads: &[Reads], taken: &BTreeSet<u32>, placed: &mut Placed,
    free: &BTreeSet<u32>,
) {
    use crate::space::{across, dot};
    let mut part = None;
    for (p, axes) in to_turn(sk, reads, taken, placed, free) {
        let ids = Said::ids(reads, taken, placed, &axes);
        if ids.is_empty() || Said::by(sk, &mut part, ids.clone(), &axes).at([0.0; 3], 0.0).1 {
            continue;
        }
        // the axis about which alone it may still turn, what is said of it holding
        let about = axes.iter().rev().enumerate().find_map(|(i, &k)| {
            let ids = Said::ids(reads, taken, placed, &[k]);
            if ids.is_empty() {
                return None;
            }
            let mut said = Said::by(sk, &mut part, ids, &axes);
            let own = said.from[axes.len() - 1 - i];
            if !said.at(own, 0.0).1 {
                return None;
            }
            let (a, b) = across(own);
            let (ra, rb) = (said.rate(a, 0.0), said.rate(b, 0.0));
            let of = |x: &[f64], y: &[f64]| x.iter().zip(y).map(|(x, y)| x * y).sum::<f64>();
            let (aa, bb, ab) = (of(&ra, &ra), of(&rb, &rb), of(&ra, &rb));
            (aa * bb - ab * ab > 1e-6 * aa * bb && dot(own, own) > 0.0).then_some(own)
        });
        let Some(about) = about else { continue };
        let mut said = Said::by(sk, &mut part, ids, &axes);
        if let Some((by, even)) = said.least(about) {
            placed.asked |= even;
            if even && !settled_by_more(sk, reads, placed, p, &axes, &said.ids, (about, by)) {
                placed.even.insert(p);
            }
            turn_frame(sk, about, by, &axes);
        }
    }
}

/// Whether something but the statements `ids`, which frame `p` turned by `by` about `k` and turned
/// as far the other way meet alike, may say which of the two it stands in: a direction of it said
/// against what is not placed yet, or that the two meet differently, or a second place of it, off
/// its origin.
fn settled_by_more(
    sk: &Sketch, reads: &[Reads], placed: &Placed, p: usize, axes: &[usize], ids: &BTreeSet<u32>,
    (k, by): ([f64; 3], f64),
) -> bool {
    // (what is said between things of the part alone goes round with it)
    let within = |r: &Reads| r.axes.iter().all(|a| axes.contains(a))
        && r.planes.iter().all(|&f| f == p)
        && r.pts.iter().all(|&q| frame_of(sk, q) == Some(p));
    let of = |r: &&Reads| r.stated && !ids.contains(&r.id) && !within(r)
        && (r.puts[0].0.iter().any(|k| axes.contains(k)) || r.puts[0].1.contains(&p));
    let (turns, places): (Vec<&Reads>, Vec<&Reads>) =
        reads.iter().filter(of).partition(|r| r.turns);
    let origin = |r: &&Reads| r.puts[0].0.is_empty() && r.pts.iter()
        .filter(|&&q| frame_of(sk, q) == Some(p))
        .all(|&q| sk.point_held(q) && sk.point_xy(q) == (0.0, 0.0));
    if places.len() > 1 && !places.iter().all(origin)
        || !turns.iter().all(|r| r.axes.iter().all(|a| placed.axes[*a] || axes.contains(a)))
    {
        return true;
    }
    let mut part = None;
    turns.iter().any(|r| {
        let mut said = Said::by(sk, &mut part, BTreeSet::from([r.id]), axes);
        let (one, other) = (said.at(k, by).0, said.at(k, -by).0);
        let sum = |r: &[f64]| r.iter().map(|v| v * v).sum::<f64>();
        let (one, other) = (sum(&one), sum(&other));
        (one - other).abs() > 1e-9 * (one + other) + 1e-18
    })
}

/// `axes` turned by `by` about `k`, a number left by its rounding alone at nought there.
fn turn_frame(sk: &mut Sketch, k: [f64; 3], by: f64, axes: &[usize]) {
    turn(sk, k, by.dsin(), by.dcos(), axes);
    for q in axes.iter().flat_map(|&r| sk.axes[r].d).collect::<Vec<u32>>() {
        let p = &mut sk.params[q as usize];
        if p.value.abs() < 8.0 * f64::EPSILON {
            p.value = 0.0;
        }
    }
}

/// Whether axis `r` may still be turned.
fn loose(sk: &Sketch, r: usize, placed: &Placed) -> bool {
    !placed.axes[r] && !sk.axes[r].d.iter().any(|&q| sk.params[q as usize].fixed)
}

/// `axes` turned by the least turn that takes `from` onto `to`, where there is one: about their
/// cross product, whose length is its sine.  Whether there was.
fn carry(sk: &mut Sketch, from: [f64; 3], to: [f64; 3], axes: &[usize]) -> bool {
    use crate::space::{cross, dot, norm, normalised};
    let (Some(from), Some(to)) = (normalised(from), normalised(to)) else { return false };
    let c = dot(from, to);
    if 1.0 + c < 1e-9 {
        return false;
    }
    let w = cross(from, to);
    if let Some(about) = normalised(w) {
        turn(sk, about, norm(w), c, axes);
    }
    true
}

/// `axes` turned about the unit `k` by the turn of this `sine` and `cosine` (Rodrigues).
fn turn(sk: &mut Sketch, k: [f64; 3], sine: f64, cosine: f64, axes: &[usize]) {
    use crate::space::{add, cross, dot, scale};
    for &r in axes {
        let a = sk.axes[r].d.map(|q| sk.params[q as usize].value);
        let along = scale(k, dot(k, a) * (1.0 - cosine));
        let a = add(add(scale(a, cosine), scale(cross(k, a), sine)), along);
        for (q, v) in sk.axes[r].d.into_iter().zip(a) {
            sk.params[q as usize].value = v;
        }
    }
}

/// **Each plane whose normal a round solved against its axes' `u × v` turned over** (#629): a
/// normal is found alone first, without its rows, and would then be seeded along `u × v` again
/// (`Sketch::seed_normals`), a half turn from its statement, at its rows' cut.  The plane is
/// turned over instead: its `v` reversed, else its `u`, whichever is still free.
fn turn_over(sk: &mut Sketch, item: &BTreeSet<u32>, placed: &Placed) {
    use crate::space::{cross, dot};
    for p in sk.charted() {
        let pl = &sk.frames[p];
        let Some(n) = pl.normal.map(|n| n as usize) else { continue };
        if !sk.axes[n].d.iter().all(|q| item.contains(q)) {
            continue;
        }
        let d = |r: usize| sk.axes[r].d.map(|q| sk.params[q as usize].value);
        if dot(cross(d(pl.u as usize), d(pl.v as usize)), d(n)) >= 0.0 {
            continue;
        }
        let free = |r: usize| {
            !placed.axes[r] && !sk.axes[r].d.iter().any(|&q| sk.params[q as usize].fixed)
        };
        let Some(r) = [pl.v as usize, pl.u as usize].into_iter().find(|&r| free(r)) else {
            continue;
        };
        for q in sk.axes[r].d {
            sk.params[q as usize].value = -sk.params[q as usize].value;
        }
    }
}

/// Every axis `of` picks that a plane holds along a drawn line (`Chart::along`) turned to the line
/// as it now stands — seeded before its line's points were placed, it may stand far from it, which
/// its row (sensed, #535) would bring back the long way round.
fn align(sk: &mut Sketch, of: impl Fn(usize) -> bool) {
    for (r, l) in sk.axes_along() {
        if of(r) && !sk.axes[r].d.iter().any(|&q| sk.params[q as usize].fixed) {
            sk.turn_axis_along(r, l);
        }
    }
}

/// Every hidden point put where its point now stands — after a pass that moved planes or
/// points without the lift rows that tie them.
pub(crate) fn relift(sk: &mut Sketch) {
    for k in 0..sk.lifts.len() {
        let p = sk.lifts[k].point as usize;
        if sk.lifted_off(p) {
            let at = sk.world_point(p);
            for i in 0..3 {
                let q = sk.lifts[k].x[i] as usize;
                sk.params[q].value = at[i];
            }
        }
    }
}
