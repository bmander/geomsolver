//! **A part mated by what it made starts where its own solve, placed whole, puts it** (#904 A5).
//!
//! An instance read as a frame (#548) stands in a square frame of its own, and a mate on its
//! datums seeds that frame where the mate puts it (#764, `views::place`).  A part placed instead
//! by relations on what it made — a gear's axis along a shaft, a pinion's square to another —
//! has nothing to seed it from before it is solved: its frame's six numbers are read, through
//! every point it draws, by every row of its body, so the document is one block of the part's
//! whole layout and its placement together, and a part with a delicate solve of its own (the
//! hypoid pair's face mill, balanced on envelopes) does not come out of it.  But a part is a
//! function of the frame it stands in (#461): solved once where its frame stands, it is placed
//! by a rigid motion, and the mate is six numbers.  So it is seeded as a designer would place it:
//!
//! 1. **alone**: its body's rows, and the document's rows over nothing but what it made (a
//!    balance its caller states of its margins), solved with its frame held where it stands —
//!    `boundary::split`'s reading of it, every input held;
//! 2. **its frame placed**: the document solved for its frame with everything it made that
//!    stands in space — a point's lift (what a relation in space reads of a point), a point in
//!    space, a plane's place, an axis's direction and foot — carried rigidly by the frame
//!    (`Sketch::rigid`, a fixed combination of the frame's place and axes, derived as a ring's
//!    copies are) and the rest of it held, its own rows set aside: the mate's six numbers;
//! 3. **the document solved** from there with its own coordinates held — a point's numbers in
//!    the plane or the frame it is drawn in, a radius, a number, a contact's place along what it
//!    is on — so what it made moves only as its frame carries it, and what a rigid motion does
//!    not carry (an axis's foot, the point of its line nearest the world's origin; a contact's
//!    place on a surface charted by the world's axes) is found again.
//!
//! Each is kept only where it settles, and nothing is kept unless all do: the seeds are then
//! the document's own answer, which its solve confirms, and otherwise stand as they were.  A part
//! that reads anything the document places besides its frame (an entity it is handed) is not a
//! function of its frame alone, and is left to the document's solve.
use crate::boundary::{reduced, split, World};
use crate::constraints::Constraint;
use crate::model::{EntKind, EntRef, Excerpt, Excerpts, Sketch};
use crate::program::Elaborated;
use crate::solve::{solve, SolveOpts};
use std::collections::{BTreeMap, BTreeSet};

/// A part mated by what it made: its frame, that frame's numbers, its own, and the rows it is
/// solved alone by.
struct Mated {
    f: usize,
    frame: BTreeSet<u32>,
    own: BTreeSet<u32>,
    alone: BTreeSet<u32>,
}

/// Every part mated by relations on what it made, seeded solved and placed (see the module).
pub(crate) fn seat(e: &mut Elaborated) {
    let prog = &e.program;
    let mut drawn: Vec<_> = e.map.instances.iter()
        .filter(|i| i.drawn && prog.components[i.comp].braced())
        .filter_map(|i| e.map.ent_named(&crate::flatten::instance_frame(name(&i.prefix)))
            .filter(|f| f.kind == EntKind::Frame).map(|f| (i, f.i())))
        .collect();
    if drawn.is_empty() {
        return;
    }
    let mut world = None;
    let parts = mated(e, &mut drawn, &mut world);
    let Some(world) = world.filter(|_| !parts.is_empty()) else { return };
    if let Some(x) = placed(&e.sketch, &world, &parts) {
        e.sketch.set_x(&x);
    }
}

/// The instances of `drawn` (each with its frame) mated by what they made, the outermost first:
/// a part inside one taken is solved with it.  The document's reading shared by every instance
/// (`World`) is made in `world` on the first that might be, so a document with none pays nothing.
fn mated(e: &Elaborated, drawn: &mut [(&crate::program::Instanced, usize)],
    world: &mut Option<World>) -> Vec<Mated> {
    let sk = &e.sketch;
    drawn.sort_by_key(|(i, _)| i.path.0.len());
    let free: BTreeMap<&str, u32> =
        sk.free_numbers().map(|(n, p)| (n.as_str(), p)).collect();
    let datums = datums(sk);
    let mut taken: Vec<&crate::program::Instanced> = Vec::new();
    let mut parts = Vec::new();
    'inst: for &(inst, f) in drawn.iter() {
        if taken.iter().any(|t| t.contains(&inst.path)) {
            continue;
        }
        if !sk.frames[f].chart.as_ref().is_some_and(|c| c.square) {
            continue;
        }
        let frame = frame_params(sk, f, &datums);
        if frame.iter().all(|&p| sk.params[p as usize].fixed) {
            continue;
        }
        let world: &World = world.get_or_insert_with(|| World::of(sk, &e.map));
        let s = split(sk, world, inst);
        // what it made, with the numbers its call left unknown (`mn`), which its rows find
        let mut own: BTreeSet<u32> = s.own.difference(&frame).copied().collect();
        own.extend(free.range(inst.prefix.as_str()..)
            .take_while(|(k, _)| k.starts_with(&inst.prefix)).map(|(_, &p)| p));
        let within = |p: &u32| own.contains(p) || frame.contains(p) || Some(*p) == sk.zero;
        let held = |p: &u32| sk.params[*p as usize].fixed
            && world.owner.get(p).is_none_or(|o| s.made.contains(o));
        let mut alone = s.kept.clone();
        let mut mates = 0;
        // (its rows and those that read what it made, and no other of the document's, #1986)
        let rows: BTreeSet<usize> = s.kept.iter().map(|&id| world.index(id))
            .chain(own.iter().flat_map(|&p| world.reading(p))).collect();
        for (c, cols) in rows.into_iter().map(|k| (&sk.constraints[k], &world.cols[k]))
            .filter(|(c, _)| c.acts()) {
            if s.kept.contains(&c.id) {
                // its rows read what it made, its frame and what it holds of its own, and nothing
                // the document places: it is a function of its frame alone
                if !cols.iter().all(|p| within(p) || held(p)) {
                    continue 'inst;
                }
            } else if cols.iter().any(|p| own.contains(p)) {
                // the document's rows over it: those reading nothing else are its own as well (a
                // balance of its numbers), and the rest place it
                if cols.iter().all(within) {
                    alone.insert(c.id);
                } else {
                    mates += 1;
                }
            }
        }
        if mates == 0 {
            continue;
        }
        taken.push(inst);
        parts.push(Mated { f, frame, own, alone });
    }
    parts
}

/// The numbers `sk` comes to with each of `parts` solved alone where its frame stands, its frame
/// placed with what it made carried rigidly, and the whole solved from there with the parts' own
/// coordinates held — `None` where a step does not settle.
fn placed(sk: &Sketch, world: &World, parts: &[Mated]) -> Option<Vec<f64>> {
    let mut x = sk.get_x();
    // 1. each alone, its frame held where it stands
    let mut excerpts = Apart::new(sk, parts);
    for part in parts {
        // (by what it reads, and where it reads what no excerpt holds, in the whole document)
        let excerpt = excerpts.as_mut().and_then(|from| from.of(part));
        let (mut alone, at) = match excerpt {
            Some(Excerpt { sk, params, .. }) => (sk, Some(params)),
            None => (reduced(sk, &part.alone, |p, fixed| fixed || !part.own.contains(&p)), None),
        };
        // which of its numbers each of the part's own is
        let here = |p: u32| match &at {
            Some(params) => params.binary_search(&p).expect("its own numbers are its excerpt's"),
            None => p as usize,
        };
        let its_own: BTreeSet<u32> = part.own.iter().map(|&p| here(p) as u32).collect();
        // and only its own stated orientations: another's seeds may break one, which the
        // document's solve crosses (`solve::steer`) and this one could not
        let kept: BTreeSet<String> = alone.orientations.keys().filter(|k| {
            let its = |p: usize| alone.point_all_params(p).iter().any(|q| its_own.contains(q));
            crate::decompose::branch_key_points(k).is_some_and(|ps| ps.into_iter().any(its))
        }).cloned().collect();
        alone.orientations.retain(|k, _| kept.contains(k));
        // The isolated system includes the original seeds, held inputs and branch.
        // Keep its entire indexed sketch in the key, conservatively missing on a
        // renumbering of it. Neither the placement nor the final assembly solve is cached.
        use crate::archive::Wire;
        let slot = crate::object::Slot::new(sk, "pose", |out| {
            its_own.put(out)?;
            alone.put(out)
        });
        let pose = match slot.as_ref().and_then(|s| s.load::<Vec<f64>>()) {
            Some(values) if values.len() == part.own.len() => values,
            _ => {
                if !solve(&mut alone, SolveOpts::default()).settled() { return None }
                let values: Vec<_> =
                    its_own.iter().map(|&p| alone.params[p as usize].value).collect();
                if let Some(s) = slot { s.save(&values); }
                values
            }
        };
        for (&p, value) in part.own.iter().zip(pose) { x[p as usize] = value; }
    }
    // 2. each frame placed, what each part made standing in space carried with it rigidly
    // (`Sketch::rigid`) — its points' lifts by their own rows — and the rest of it held, none of
    // its rows but those lifts' and those over its frame alone
    let mut framed = sk.clone();
    framed.set_x(&x);
    let lift = |c: &crate::constraints::Constraint| {
        matches!(c.kind, crate::constraints::CKind::Lift | crate::constraints::CKind::ChartLift)
    };
    // (the parts whose own each row is, so no part is asked of another's, #1986)
    let mut whose: BTreeMap<u32, Vec<&Mated>> = BTreeMap::new();
    for part in parts {
        for &id in &part.alone {
            whose.entry(id).or_default().push(part);
        }
    }
    let kept: BTreeSet<u32> = sk.constraints.iter().zip(&world.cols)
        .filter(|(c, cols)| lift(c) || whose.get(&c.id).into_iter().flatten().all(|part| {
            cols.iter().all(|p| part.frame.contains(p) || Some(*p) == sk.zero)
        }))
        .map(|(c, _)| c.id)
        .collect();
    framed.keep_rows(|c| kept.contains(&c.id));
    let mut places = Places::of(&framed);
    for part in parts {
        carry(&mut framed, &mut places, part)?;
    }
    if !solve(&mut framed, SolveOpts::default()).settled() {
        return None;
    }
    // 3. the document solved from there with the parts' own coordinates held: what stands in
    // space is solved from where its frame carried it, and a contact's place on a surface the
    // world's axes chart is found again
    let mut placed = sk.clone();
    placed.set_x(&framed.get_x()[..sk.params.len()]);
    let coordinates = coordinates(sk);
    for &p in parts.iter().flat_map(|part| &part.own).filter(|p| coordinates.contains(p)) {
        placed.params[p as usize].fixed = true;
    }
    solve(&mut placed, SolveOpts::default()).settled().then(|| placed.get_x())
}

/// The document each part is solved alone out of (`Excerpts`), every number of it held, and its
/// rows: those some part is solved by and those that place an axis, each carried but for the part's.
struct Apart {
    held: Sketch,
    free: Vec<bool>,
    rows: Vec<Constraint>,
    at: BTreeMap<u32, usize>,
    from: Excerpts,
}

impl Apart {
    fn new(sk: &Sketch, parts: &[Mated]) -> Option<Apart> {
        let free = sk.params.iter().map(|p| !p.fixed).collect();
        let mut held = sk.clone();
        held.params.iter_mut().for_each(|p| p.fixed = true);
        let mine: BTreeSet<u32> = parts.iter().flat_map(|p| p.alone.iter().copied()).collect();
        // (which axes are placed is asked of the document as it is, as `Sketch::keep_rows` asks it)
        let mut rows = sk.kept_rows(|c| mine.contains(&c.id));
        rows.iter_mut().for_each(|c| c.carried = true);
        let at = rows.iter().enumerate().filter(|(_, c)| mine.contains(&c.id))
            .map(|(i, c)| (c.id, i)).collect();
        let from = Excerpts::new(&held, &rows)?;
        Some(Apart { held, free, rows, at, from })
    }

    /// `part` as a drawing of its own, its own numbers free.
    fn of(&mut self, part: &Mated) -> Option<Excerpt> {
        let own: Vec<usize> = part.alone.iter().filter_map(|id| self.at.get(id).copied())
            .collect::<BTreeSet<usize>>().into_iter().collect();
        let free = |q: &&u32| self.free[**q as usize];
        for &q in part.own.iter().filter(free) {
            self.held.params[q as usize].fixed = false;
        }
        own.iter().for_each(|&i| self.rows[i].carried = false);
        let found = self.from.of(&self.held, &self.rows, &own, &part.own);
        own.iter().for_each(|&i| self.rows[i].carried = true);
        for &q in &part.own {
            self.held.params[q as usize].fixed = true;
        }
        found
    }
}

/// `part`'s places in space made rigid with its frame in `sk` (`Sketch::rigid`), and the rest of
/// its own numbers held but its points' lifts, which their rows carry: each point in space, each
/// plane's place and each axis's direction and foot a fixed combination of the frame's place and
/// its axes' directions (its normal minted where the drawing has none), standing where it does.
/// `None` where the frame is itself derived or its axes are degenerate.
fn carry(sk: &mut Sketch, places: &mut Places, part: &Mated) -> Option<()> {
    use crate::model::Derivation;
    use crate::space::{cross, dot, sub};
    let is_derived = |q: u32| places.derived.contains(&q);
    if part.frame.iter().any(|&q| is_derived(q)) {
        return None;
    }
    let n = sk.plane_normal(part.f, "");
    let c = sk.frames[part.f].chart.clone()?;
    let e = [c.u as usize, c.v as usize, n].map(|a| sk.axes[a].d);
    let val = |sk: &Sketch, q: u32| sk.params[q as usize].value;
    let e0 = e.map(|d| d.map(|q| val(sk, q)));
    let o0 = c.o.map(|q| val(sk, q));
    // a vector's numbers along the axes as they stand: the rows of the basis's inverse
    let det = dot(e0[0], cross(e0[1], e0[2]));
    if !(det.abs() > 1e-12) {
        return None;
    }
    let inv = [cross(e0[1], e0[2]), cross(e0[2], e0[0]), cross(e0[0], e0[1])];
    let mut rigid = Vec::new();
    let mut made: BTreeSet<u32> = BTreeSet::new();
    let its: BTreeSet<usize> =
        part.own.iter().filter_map(|q| places.at.get(q)).flatten().copied().collect();
    for (qs, point) in its.into_iter().map(|i| places.all[i]) {
        let fit =
            |q: &u32| part.own.contains(q) && !sk.params[*q as usize].fixed && !is_derived(*q);
        if !qs.iter().all(fit) {
            continue;
        }
        let w = qs.map(|q| val(sk, q));
        let w = if point { sub(w, o0) } else { w };
        let k = inv.map(|r| dot(r, w) / det);
        for i in 0..3 {
            let mut terms = if point { vec![(c.o[i], 1.0)] } else { Vec::new() };
            terms.extend((0..3).map(|j| (e[j][i], k[j])));
            rigid.push(Derivation { param: qs[i], terms, plus: 0.0 });
        }
        made.extend(qs);
    }
    // a point's lift follows its own row, so a bound read of it can be crossed (`solve::steer`)
    let free = |q: &&u32| {
        !made.contains(q) && !places.lifted.contains(q) && !is_derived(**q)
    };
    for &q in part.own.iter().filter(free) {
        sk.params[q as usize].fixed = true;
    }
    places.derived.extend(rigid.iter().map(|d| d.param));
    sk.rigid.extend(rigid);
    Some(())
}

/// **What a drawing holds in space that a frame may carry**, read once for every part (`carry`,
/// #1986): each point in space, each plane's place and each axis's direction and, where it has
/// one, foot, in turn — whether it is a place — with those each number is one of; the numbers of
/// its hidden points, and those worked out from others.
struct Places {
    all: Vec<([u32; 3], bool)>,
    at: BTreeMap<u32, Vec<usize>>,
    lifted: BTreeSet<u32>,
    derived: BTreeSet<u32>,
}

impl Places {
    fn of(sk: &Sketch) -> Places {
        let mut all: Vec<([u32; 3], bool)> = Vec::new();
        for p in sk.points.iter().filter(|p| p.plane.is_none() && p.chart.is_none()) {
            all.extend(p.z.map(|z| ([p.x, p.y, z], true)));
        }
        all.extend(sk.frames.iter().filter_map(|f| f.chart.as_ref()).map(|f| (f.o, true)));
        for (a, placed) in sk.axes.iter().zip(sk.placed_axes()) {
            all.push((a.d, false));
            all.extend(placed.then_some((a.a, true)));
        }
        let mut at: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
        for (i, q) in all.iter().enumerate().flat_map(|(i, (qs, _))| qs.map(|q| (i, q))) {
            at.entry(q).or_default().push(i);
        }
        Places {
            all, at, lifted: sk.lifts.iter().flat_map(|l| l.x).collect(),
            derived: sk.derived().into_iter().map(|d| d.param).collect(),
        }
    }
}

/// An instance's name from its prefix: `pair` of `pair.`.
fn name(prefix: &str) -> &str {
    prefix.trim_end_matches('.')
}

/// The datums standing where each frame does (`Place::Of`), by that frame.
pub(super) fn datums(sk: &Sketch) -> BTreeMap<u32, Vec<usize>> {
    let mut out: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
    for (g, c) in sk.frames.iter().enumerate().filter_map(|(g, f)| Some((g, f.chart.as_ref()?))) {
        if let crate::model::Place::Of(f) = c.place {
            out.entry(f).or_default().push(g);
        }
    }
    out
}

/// The numbers frame `f` stands by: its place and its axes', and those of the datums standing
/// where it does (`Place::Of`, `datums` by the frame each is of), with their origins.
pub(super) fn frame_params(
    sk: &Sketch, f: usize, datums: &BTreeMap<u32, Vec<usize>>,
) -> BTreeSet<u32> {
    let mut out = BTreeSet::new();
    for g in std::iter::once(f).chain(datums.get(&(f as u32)).into_iter().flatten().copied()) {
        let Some(c) = &sk.frames[g].chart else { continue };
        out.extend(sk.own_params(EntRef::frame(g)));
        out.extend(c.o);
        out.extend(sk.point_all_params(c.origin as usize));
        for a in c.axes() {
            out.extend(sk.own_params(EntRef::new(EntKind::Axis, a as usize)));
        }
    }
    out
}

/// The numbers a rigid motion of the frame they are drawn in leaves as they are: a
/// point's coordinates in the plane or the frame it is drawn in, a radius, a number of the
/// drawing's, a contact's place along what it is on, a joint's rate and advance.  Its places in
/// space — an axis, a plane's place, a point in space, a point's lift — are not among them.
fn coordinates(sk: &Sketch) -> BTreeSet<u32> {
    let mut out: BTreeSet<u32> = BTreeSet::new();
    for (i, p) in sk.points.iter().enumerate() {
        if p.plane.is_some() || p.chart.is_some() {
            out.extend(sk.point_all_params(i));
        }
    }
    out.extend(sk.circles.iter().map(|c| c.radius));
    out.extend(sk.arcs.iter().map(|a| a.radius));
    out.extend(sk.free_vars.values().copied());
    out.extend(sk.constraints.iter().filter_map(|c| c.place()).map(|(_, t)| t));
    for j in sk.frames.iter().filter_map(|f| f.joint.as_ref()) {
        out.extend([j.ratio, j.advance]);
    }
    out
}
