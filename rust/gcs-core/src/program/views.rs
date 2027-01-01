//! What a solve says about planes that elaboration could not: two planes of a projection that
//! came out parallel, two lines meant to have a common perpendicular that came out parallel
//! (E065), and two planes that lie on one another (W113, `docs/planes-plan.md`).

#[allow(unused_imports)]
use crate::fmath::Det;
use super::{Code, Diag, SourceMap};
use crate::constraints::{CKind, Constraint};
use crate::model::{EntKind, EntRef, Origin, Owner, Sketch};
use std::collections::{BTreeMap, BTreeSet};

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
        let around = sk.frames[f].rides.iter().rev().map(|&g| g as usize)
            .find(|&g| sk.frames[g].chart.is_some());
        if let Some(g) = around {
            sk.seed_at_frame(f, g);
        }
    }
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
fn points(sk: &Sketch, e: EntRef, out: &mut Vec<usize>, depth: u32) {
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
/// The drawing in a plane never places it: its seeds are what is to be read through it.  Where the
/// drawing says where a plane stands (its origin on a point in space the solve finds), a statement
/// between it and another unplaced waits until it is placed: solved here, each would go part of the
/// way to the other's seed and lean to it, and the solve would carry the lean on (#1423).  Nothing
/// else moves; the hidden points are put back where their points now stand.  What nothing
/// places keeps its seed.
///
/// Which planes stand turned as the statements say, and not merely as they were seeded: each
/// plane both of whose axes are held or placed here.
pub(crate) fn place(sk: &mut Sketch, memo: &PlaceMemo) -> Vec<bool> {
    // where every axis and plane is held already there is nothing to place, and nothing to
    // remember: `held` reads what is fixed, which placing never changes
    if Placed::held(sk).all() {
        return place_planes(sk);
    }
    // what was placed from these very statements and seeds before — an earlier pass of
    // `elaborate`, or this pass with nothing moved since — is placed as it was then
    let key = fingerprint(sk);
    if let Some(done) = memo.done.borrow().iter().find(|d| d.key == key) {
        for &(q, v) in &done.moved {
            sk.params[q].value = v;
        }
        return done.placed.clone();
    }
    let before: Vec<u64> = sk.params.iter().map(|p| p.value.to_bits()).collect();
    // a stage of its own (#851): a round's solve and its diagnosis are of everything it places
    let planes = sk.frames.len();
    let placing = || crate::progress::Work::place(planes);
    let placed = crate::progress::during(placing, || place_planes(sk));
    let moved = sk.params.iter().enumerate()
        .filter(|(q, p)| p.value.to_bits() != before[*q])
        .map(|(q, p)| (q, p.value))
        .collect();
    memo.done.borrow_mut().push(Placing { key, moved, placed: placed.clone() });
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
}

struct Placing {
    key: [u64; 2],
    moved: Vec<(usize, f64)>,
    placed: Vec<bool>,
}

/// What `place` reads of `sk`, hashed: every number (its value to the bit and whether it is
/// held), every point, line, axis, plane, lift, turned, mirrored or carried copy and constraint,
/// as their debug text writes them — two independent 64-bit hashes, so two inputs that differ
/// share neither.
fn fingerprint(sk: &Sketch) -> [u64; 2] {
    struct Hash([u64; 2]);
    impl Hash {
        fn bytes(&mut self, bs: &[u8]) {
            for &b in bs {
                self.0[0] = (self.0[0] ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3);
                self.0[1] = (self.0[1] ^ u64::from(b)).wrapping_mul(0x9e37_79b9_7f4a_7c15).rotate_left(29);
            }
        }
    }
    impl std::fmt::Write for Hash {
        fn write_str(&mut self, s: &str) -> std::fmt::Result {
            self.bytes(s.as_bytes());
            Ok(())
        }
    }
    let mut h = Hash([0xcbf2_9ce4_8422_2325, 0x84222325cbf29ce4]);
    use std::fmt::Write;
    // a parameter by what placing reads of it, its value and whether it is held, not its name
    for p in &sk.params {
        h.bytes(&p.value.to_bits().to_le_bytes());
        h.bytes(&[u8::from(p.fixed)]);
    }
    let _ = write!(h, "{:?}{:?}{:?}{:?}{:?}{:?}{:?}{:?}{:?}", sk.points, sk.lines, sk.axes,
                   sk.frames, sk.lifts, sk.turns, sk.mirrors, sk.rigid, sk.constraints);
    h.0
}

/// `place`, unsaid.
fn place_planes(sk: &mut Sketch) -> Vec<bool> {
    align(sk, |_| true);
    // a plane's normal is read off its axes: placed with them, and turned to them once they are,
    // or solved with them where a statement reads it (`solve_taken`)
    sk.seed_normals();
    let mut placed = Placed::held(sk);
    if placed.all() {
        return placed.turned(sk);
    }
    let (reads, drawn) = statements(sk);
    let mut taken: BTreeSet<u32> = BTreeSet::new();
    let along = sk.axes_along();
    let seeds: Vec<f64> = sk.params.iter().map(|p| p.value).collect();
    // whether something was taken, or placed by what is said of it alone, since the last solve of
    // all that is taken
    let mut unsolved = false;
    for _ in 0..sk.frames.len() + sk.axes.len() + 1 {
        let newly = placed.carried(sk, &along);
        let before = taken.len();
        let ready = |r: &Reads| {
            r.through.iter().all(|&p| placed.planes[p]) && !drawn.waits(r, &placed)
        };
        for r in &reads {
            let unplaced = r.axes.iter().any(|&k| !placed.axes[k])
                || r.planes.iter().any(|&p| !placed.planes[p]);
            if unplaced && ready(r) {
                taken.insert(r.id);
            }
        }
        // a plane placed by an axis it is said to be on is placed by what says where that axis
        // runs, though its direction is placed already
        let running = |of: &BTreeSet<u32>| -> Vec<u32> {
            let by: BTreeSet<usize> = reads.iter()
                .filter(|r| of.contains(&r.id) && r.planes.iter().any(|&p| !placed.planes[p]))
                .flat_map(|r| r.stands.iter().copied()).collect();
            reads.iter().filter(|r| ready(r) && r.stands.iter().any(|k| by.contains(k)))
                .map(|r| r.id).collect()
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
        let mut alone: BTreeSet<u32> = reads.iter()
            .filter(|r| taken.contains(&r.id) && drawn.unplaced(r, &placed).len() == 1)
            .map(|r| r.id).collect();
        alone.extend(running(&alone));
        let tied = reads.iter()
            .any(|r| taken.contains(&r.id) && drawn.unplaced(r, &placed).len() > 1);
        if tied && !alone.is_empty() {
            let stood = placed.count();
            solve_taken(sk, &reads, &alone, &seeds, &mut placed);
            if placed.count() > stood {
                continue;
            }
        }
        unsolved = false;
        // tied to what rides on it and free to move, a thing is solved with it from where it
        // stands alone and what rides follows
        let follows = tied && ridden(sk, &reads, &taken, &drawn, &placed, &seeds);
        let from = follows.then(|| sk.params.iter().map(|p| p.value).collect::<Vec<f64>>());
        solve_taken(sk, &reads, &taken, from.as_ref().unwrap_or(&seeds), &mut placed);
        if follows {
            // and an axis along a line runs as the line now does, its frame moved
            sk.seed_normals();
            align(sk, |r| !placed.axes[r]);
        }
    }
    sk.seed_normals();
    relift(sk);
    placed.turned(sk)
}

/// Which axes and which planes `place` has placed so far.
struct Placed {
    axes: Vec<bool>,
    planes: Vec<bool>,
}

impl Placed {
    /// What stands before anything is solved: the axes held (a plane's normal with both its
    /// plane's axes) and the planes fixed.
    fn held(sk: &Sketch) -> Placed {
        let mut axes: Vec<bool> = (0..sk.axes.len()).map(|r| held(sk, &sk.axes[r].d)).collect();
        for pl in sk.frames.iter().filter_map(|f| f.chart.as_ref()) {
            if let Some(n) = pl.normal {
                axes[n as usize] = axes[pl.u as usize] && axes[pl.v as usize];
            }
        }
        let planes = (0..sk.frames.len()).map(|p| sk.plane_fixed(p)).collect();
        Placed { axes, planes }
    }

    /// Whether every axis and plane is placed.
    fn all(&self) -> bool {
        self.axes.iter().all(|&b| b) && self.planes.iter().all(|&b| b)
    }

    /// How many axes and planes are placed.
    fn count(&self) -> usize {
        self.axes.iter().chain(&self.planes).filter(|&&b| b).count()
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
    fn carried(&mut self, sk: &mut Sketch, along: &[(usize, usize)]) -> bool {
        let mut newly = false;
        // a line drawn over a normal runs as the frame the last round placed turns it
        sk.seed_normals();
        for &(r, l) in along {
            if !self.axes[r] && self.runs(sk, l) && sk.turn_axis_along(r, l) {
                self.axes[r] = true;
                newly = true;
            }
        }
        for p in sk.charted() {
            let pl = &sk.frames[p];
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
            sk.seed_normals();
        }
        newly
    }

    /// Whether it is known which way line `l` runs: its ends drawn in one frame turned as it will
    /// stand, or each where it will be — held in space, or drawn in a frame placed.  A point held
    /// in a frame moves with the frame, so held it says nothing until the frame stands (#1910).
    fn runs(&self, sk: &Sketch, l: usize) -> bool {
        let ends = [sk.lines[l].p1 as usize, sk.lines[l].p2 as usize];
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
/// solved.  `stands`: the axes it says the place of (`Constraint::axes_placed_by`).
struct Reads {
    id: u32,
    axes: Vec<usize>,
    stands: Vec<usize>,
    planes: Vec<usize>,
    through: Vec<usize>,
    pts: Vec<usize>,
}

/// What each axis stands for: a plane's `u`, `v` and normal are its plane, any other is its own.
fn stand_for(sk: &Sketch) -> Vec<EntRef> {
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

/// The planes and the axes the drawing places, and what each axis stands for.
struct Drawn {
    of: Vec<EntRef>,
    by: BTreeSet<EntRef>,
}

impl Drawn {
    /// The things a statement reads that are not placed.
    fn unplaced(&self, r: &Reads, placed: &Placed) -> BTreeSet<EntRef> {
        r.axes.iter().filter(|&&k| !placed.axes[k]).map(|&k| self.of[k])
            .chain(r.planes.iter().filter(|&&p| !placed.planes[p])
                .map(|&p| EntRef::new(EntKind::Frame, p)))
            .collect()
    }

    /// Whether a statement is between two things not placed, one of which the drawing places.
    fn waits(&self, r: &Reads, placed: &Placed) -> bool {
        let things = self.unplaced(r, placed);
        things.len() > 1 && things.iter().any(|e| self.by.contains(e))
    }
}

/// The statements that may place an axis or a plane, with what each reads (`Reads`): none of the
/// intrinsic rows, a normal's, a point measured from a frame's own point in space, or one reading
/// a point in space the drawing places — and the planes and axes those last speak of.
fn statements(sk: &Sketch) -> (Vec<Reads>, Drawn) {
    let mut reads: Vec<Reads> = Vec::new();
    let mut drawn = Drawn { of: stand_for(sk), by: BTreeSet::new() };
    let normals: BTreeSet<usize> = sk.frames.iter().filter_map(|f| f.chart.as_ref()?.normal.map(|n| n as usize))
        .collect();
    for c in sk.constraints.iter().filter(|c| c.acts()) {
        if matches!(c.kind, CKind::Lift | CKind::ChartLift | CKind::AxisUnit | CKind::AxisFoot | CKind::DragTarget
            | CKind::DragSeen) {
            continue;
        }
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
        let measured = || !sk.point_held(c.args[1].ent().i());
        if c.form().is_some_and(|f| f.in_space()) && from_own() && measured() {
            continue;
        }
        let (mut axes, mut planes, mut pts) = (Vec::new(), Vec::new(), Vec::new());
        for e in c.entities() {
            match e.kind {
                EntKind::Axis => axes.push(e.i()),
                EntKind::Frame => planes.push(e.i()),
                _ => points(sk, e, &mut pts, 0),
            }
        }
        let mut through = Vec::new();
        let mut drawing = false;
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
                (Some(f), false) => through.push(f),
                // held in space: where it is said to be
                (None, true) => {}
                // a point in space that is not held is the drawing's to place, never a frame's
                (None, false) => drawing = true,
            }
        }
        for &pl in &planes {
            axes.extend([sk.frames[pl].u as usize, sk.frames[pl].v as usize]);
        }
        if drawing {
            let of = &drawn.of;
            drawn.by.extend(axes.iter().map(|&k| of[k]));
            drawn.by.extend(planes.iter().map(|&p| EntRef::new(EntKind::Frame, p)));
        }
        if drawing || axes.is_empty() && planes.is_empty() {
            continue;
        }
        let stands = c.axes_placed_by().collect();
        reads.push(Reads { id: c.id, axes, stands, planes, through, pts });
    }
    (reads, drawn)
}

/// The frame point `p` is drawn in, a plane or a spatial chart, read as the frame it stands for:
/// a frame's standard datum (`Sketch::plane_at`) stands at its frame's own place, over its axes
/// and normal, and is that frame — the first chart standing there (#764).
fn frame_of(sk: &Sketch, p: usize) -> Option<usize> {
    let pt = &sk.points[p];
    let o = sk.frames[pt.plane.or(pt.chart)? as usize].chart.as_ref()?.o;
    sk.frames.iter().position(|g| g.chart.as_ref().is_some_and(|c| c.o == o))
}

/// The frame point `p` is a point of the frame's own of: held where `frame_of` draws it, as its
/// origin is held at `(0, 0)`, so standing where the frame does.
fn own_frame(sk: &Sketch, p: usize) -> Option<usize> {
    frame_of(sk, p).filter(|_| sk.point_held(p))
}

/// **What rides on a frame not placed yet stood where the frame carries it** (#1910): what is taken
/// solved from the outside in, the frames that ride on none not placed first, then those that ride
/// on them, each with what it rides on held — so the frames a body holds along its own lines follow
/// a part whose mate leaves it a freedom, where all of it in one search stops by the order of its
/// rows.  Whether anything rides so and every statement held: where one did not, what is said of a
/// frame bears on what the frame rides on, and the numbers are no start.
fn ridden(
    sk: &mut Sketch, reads: &[Reads], taken: &BTreeSet<u32>, drawn: &Drawn, placed: &Placed,
    seeds: &[f64],
) -> bool {
    let depth = |e: &EntRef| match e.kind {
        EntKind::Frame => {
            sk.frames[e.i()].rides.iter().filter(|&&g| !placed.planes[g as usize]).count()
        }
        _ => 0,
    };
    let mut levels: BTreeMap<usize, (BTreeSet<u32>, BTreeSet<EntRef>)> = BTreeMap::new();
    for r in reads.iter().filter(|r| taken.contains(&r.id)) {
        let things = drawn.unplaced(r, placed);
        let (ids, at) = levels.entry(things.iter().map(depth).max().unwrap_or(0)).or_default();
        ids.insert(r.id);
        at.extend(things);
    }
    if levels.keys().all(|&d| d == 0) {
        return false;
    }
    let mut stood = Placed { axes: placed.axes.clone(), planes: placed.planes.clone() };
    levels.into_values().all(|(ids, things)| {
        let held = solve_taken(sk, reads, &ids, seeds, &mut stood);
        for (k, of) in drawn.of.iter().enumerate() {
            stood.axes[k] |= things.contains(of);
        }
        for e in things.iter().filter(|e| e.kind == EntKind::Frame) {
            stood.planes[e.i()] = true;
        }
        sk.seed_normals();
        held
    })
}

/// The taken statements solved alone: the unplaced axes and places they read free, everything
/// else held, the hidden points free to follow — their numbers written back, and placed what the
/// statements leave no freedom.  Each round starts from the `seeds`, not from where the last one
/// stopped, which for what it left free is chosen by its search.  Whether every statement holds.
fn solve_taken(
    sk: &mut Sketch, reads: &[Reads], taken: &BTreeSet<u32>, seeds: &[f64], placed: &mut Placed,
) -> bool {
    let stands = sk.placed_axes();
    let mut free: BTreeSet<u32> = BTreeSet::new();
    let mut read: BTreeSet<usize> = BTreeSet::new();
    for r in reads.iter().filter(|r| taken.contains(&r.id)) {
        read.extend(&r.pts);
        for &k in &r.axes {
            if !placed.axes[k] {
                free.extend(sk.axes[k].d);
            }
            // where an axis stands follows what is solved here whatever placed its direction
            // (a line it is held along, say): a plane's axes pass through its origin
            if stands[k] {
                free.extend(sk.axes[k].a);
            }
        }
        for &p in r.planes.iter().filter(|&&p| !placed.planes[p]) {
            free.extend(sk.frames[p].o);
        }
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
    let turned: BTreeSet<u32> = sk.charted().into_iter().filter(|&p| {
        sk.frames[p].normal.is_some_and(|n| sk.axes[n as usize].d.iter().any(|q| free.contains(q)))
    }).map(|p| p as u32).collect();
    if !turned.is_empty() {
        let mut alone = part_of(sk, &free, &read, taken, &BTreeSet::new());
        solve_apart(&mut alone);
        for n in turned.iter().filter_map(|&p| sk.frames[p as usize].normal) {
            for q in sk.axes[n as usize].d {
                sk.params[q as usize].value = alone.params[q as usize].value;
            }
        }
        turn_over(sk, &free, placed);
    }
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
    let mut part = part_of(sk, &item, &read, taken, &turned);
    let (under, holds) = solve_apart(&mut part);
    for &q in &item {
        sk.params[q as usize].value = part.params[q as usize].value;
    }
    turn_over(sk, &item, placed);
    // placed: what the statements taken leave no freedom, which is all a round reads of the
    // diagnosis — the rest of it (a conflict searched, the constraints worth removing named) took
    // seconds a round of a document of hundreds of planes
    let fixed = |ps: &[u32]| ps.iter().all(|q| !under.contains(q));
    for k in 0..sk.axes.len() {
        if !placed.axes[k] && sk.axes[k].d.iter().all(|q| item.contains(q)) {
            placed.axes[k] = fixed(&sk.axes[k].d);
        }
    }
    for p in sk.charted() {
        let pl = &sk.frames[p];
        let o_ok = pl.o.iter().all(|q| !item.contains(q) || !under.contains(q))
            && (held(sk, &pl.o) || pl.o.iter().all(|q| item.contains(q)));
        if !placed.planes[p] {
            placed.planes[p] = o_ok && placed.axes[pl.u as usize] && placed.axes[pl.v as usize];
        }
    }
    holds
}

/// `sk` with the statements `taken` alone and the numbers `free` to move, and the hidden points of
/// the points `read` with them, which follow their planes; the planes `turned` keep the rows that
/// tie their normal to their axes.
fn part_of(
    sk: &Sketch, free: &BTreeSet<u32>, read: &BTreeSet<usize>, taken: &BTreeSet<u32>,
    turned: &BTreeSet<u32>,
) -> Sketch {
    let mut part = sk.clone();
    let mut free = free.clone();
    for l in &sk.lifts {
        if sk.lifted_off(l.point as usize) && read.contains(&(l.point as usize)) {
            free.extend(l.x);
        }
    }
    for (i, q) in part.params.iter_mut().enumerate() {
        q.fixed = q.fixed || !free.contains(&(i as u32));
    }
    // an axis's own rows go with its own numbers: its unit row with a direction solved here,
    // its foot row with a place
    let any_free = |ps: &[u32; 3]| ps.iter().any(|q| free.contains(q));
    part.keep_rows(|c| {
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
    part
}

/// **The rows of `part` solved, each independent part of them alone** (#61): what the free numbers
/// tie together is one part, and nothing it comes to is another's.  Together they would share one
/// search, which a part whose statements disagree at the seeds stalls for all of them, and one null
/// space, whose basis mixes them, so a motion of one is read as held by another; and where either
/// falls is the order of the rows.  The numbers left free to move, of every part, and whether every
/// part came out.
fn solve_apart(part: &mut Sketch) -> (BTreeSet<u32>, bool) {
    let mut holds = true;
    let mut under: BTreeSet<u32> =
        (0..part.params.len() as u32).filter(|&q| !part.params[q as usize].fixed).collect();
    let free: Vec<BTreeSet<u32>> = part.constraints.iter().map(|c| {
        // (a row carried for the place it gives an axis is every part's, and solved in none)
        if c.carried { return BTreeSet::new() }
        crate::boundary::columns(part, c).into_iter().filter(|q| under.contains(q)).collect()
    }).collect();
    let mut parts: Vec<BTreeSet<u32>> = Vec::new();
    for cols in free.iter().filter(|cols| !cols.is_empty()) {
        let (tied, apart): (Vec<_>, Vec<_>) =
            parts.into_iter().partition(|p| !p.is_disjoint(cols));
        parts = apart;
        parts.push(tied.into_iter().flatten().chain(cols.iter().copied()).collect());
    }
    let rows = std::mem::take(&mut part.constraints);
    for q in &under {
        part.params[*q as usize].fixed = true;
    }
    for own in &parts {
        part.constraints = rows.iter().zip(&free)
            .filter(|(c, cols)| c.carried || !cols.is_disjoint(own))
            .map(|(c, _)| c.clone()).collect();
        for &q in own {
            part.params[q as usize].fixed = false;
        }
        holds &= crate::solve::solve(part, crate::solve::SolveOpts::default()).success;
        let moves: BTreeSet<u32> =
            crate::diagnose::movable(part, crate::diagnose::NUMERIC_MAX).into_iter().collect();
        for &q in own {
            part.params[q as usize].fixed = true;
        }
        under.retain(|q| !own.contains(q) || moves.contains(q));
    }
    (under, holds)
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
