//! The rebuild walk: a sketch copied through a filter, every surviving entity renumbered and
//! every reference to it following.  Deletion (`without`), copying (`copy`), pasting (`paste`)
//! and the part of a document one gesture can move (`Part`) are all this one walk, so they cannot
//! disagree about what a constraint belongs to.
//!
//! The walk's answer is a `Renumbering`: where each entity and each constraint of the source
//! went.  What a value of the model refers to, and what it cannot be without, is the value's own
//! to say (`FaceE::remapped`, `SolidDef::remapped`, `Constraint::remapped`, …), each naming every
//! field it holds; the walk decides only the order the kinds are made in and what the
//! destination's own constructors mint.

use crate::constraints::Constraint;
use crate::decompose;
use crate::expr;
use crate::model::{EntKind, EntRef, Remap, Sketch};
use std::collections::{BTreeMap, BTreeSet};

const KINDS: usize = EntKind::ALL.len();

/// **Where a rebuild put everything** (`rebuild`, `graft_onto`): each entity of the source to the
/// one it became, kind by kind, each constraint the document states to its copy, and what the
/// walk made, in the order it made it.  It is the walk's whole answer, so a caller pairing the
/// two sketches (`Part`) reads it rather than working it out again.
#[derive(Clone, Debug)]
pub struct Renumbering {
    /// Per kind (`EntKind as usize`): source index → destination index, from the moment the walk
    /// reaches the kind.  `None` before then, so a value read against a kind not yet made is
    /// caught rather than silently left behind.
    ents: [Option<Vec<Option<u32>>>; KINDS],
    /// Source constraint id → destination id.
    constraints: BTreeMap<u32, u32>,
    /// Source tangency's derivative (`Sketch::duals`) → destination's.
    duals: Vec<Option<usize>>,
    /// (source, destination) for every entity the walk made, in the order it made them: a plane
    /// it stood the source's on (`graft_onto`), and that plane's origin, are mapped but not made.
    made: Vec<(EntRef, EntRef)>,
}

impl Renumbering {
    fn new() -> Renumbering {
        Renumbering { ents: std::array::from_fn(|_| None), constraints: BTreeMap::new(),
                      duals: Vec::new(), made: Vec::new() }
    }

    /// The walk has reached `kind`, of which the source has `n`: nothing of it has come yet.
    fn open(&mut self, kind: EntKind, n: usize) {
        self.ents[kind as usize] = Some(vec![None; n]);
    }

    /// `src` is `dst` in the destination, which the walk did not make (a plane stood on).
    fn set(&mut self, src: EntRef, dst: usize) {
        let table = self.ents[src.kind as usize].as_mut().expect("the walk has reached the kind");
        table[src.i()] = Some(dst as u32);
    }

    /// `src` came along as `dst`, which the walk made.
    fn made(&mut self, src: EntRef, dst: usize) {
        self.set(src, dst);
        self.made.push((src, EntRef::new(src.kind, dst)));
    }

    /// A source entity as the destination's, if it came along.
    pub fn ent(&self, e: EntRef) -> Option<EntRef> {
        let Some(table) = &self.ents[e.kind as usize] else {
            debug_assert!(false, "{} read before the walk made any", e.kind.a());
            return None;
        };
        table.get(e.i()).copied().flatten().map(|i| EntRef::new(e.kind, i as usize))
    }

    /// A source point's index in the destination, if it came along.
    pub fn point(&self, i: usize) -> Option<usize> {
        self.ent(EntRef::point(i)).map(EntRef::i)
    }

    /// A source constraint's id in the destination, if it came along.
    pub fn constraint(&self, id: u32) -> Option<u32> {
        self.constraints.get(&id).copied()
    }

    /// (source, destination) for every entity the walk made, in the order it made them: points,
    /// lines, circles, arcs, splines, axes, planes, curves, faces, motions, traced bodies, solids,
    /// surfaces, envelopes and meshings, each kind in source order.
    pub fn pairs(&self) -> &[(EntRef, EntRef)] {
        &self.made
    }

    /// Number the members of `kind` that `whole` makes whole, as the greatest such set: each
    /// candidate numbered from `base` in source order, a member naming one that did not come going
    /// too, until nothing more goes — and what `whole` made of each over the settled table.
    fn allocate<T>(&mut self, kind: EntKind, base: usize, candidate: impl Fn(usize) -> bool,
                   n: usize, whole: impl Fn(usize, &Renumbering) -> Option<T>) -> Vec<Option<T>> {
        let mut kept: Vec<bool> = (0..n).map(candidate).collect();
        loop {
            let mut next = base as u32;
            self.ents[kind as usize] = Some(kept.iter().map(|&k| {
                k.then(|| { next += 1; next - 1 })
            }).collect());
            let made: Vec<Option<T>> =
                (0..n).map(|i| if kept[i] { whole(i, self) } else { None }).collect();
            let mut settled = true;
            for (k, m) in kept.iter_mut().zip(&made) {
                if *k && m.is_none() {
                    *k = false;
                    settled = false;
                }
            }
            if settled {
                return made;
            }
        }
    }
}

/// **Every field of a sketch, and what the walk does with it**, named with no `..`: a field
/// added to `Sketch` stops the build here until it is decided — carried by a step of the
/// walk, minted again by the destination, or left behind and said so.  It reads nothing; the
/// steps it names do the work.  A field a solve reads is an excerpt's to carry too, or to answer
/// `None` for (`model::Excerpts`), which takes the rest as a sketch's defaults.  (`next_cid` is the
/// crate's to see for this.)
fn ledger(sk: &Sketch) {
    let Sketch {
        // carried, each by the step of the walk named
        roles: _,                     // `roles`
        points: _,                    // `points`, and every kind after it by its own step
        lines: _,
        circles: _,
        arcs: _,
        splines: _,
        axes: _,                      // `axes_and_planes`
        frames: _,
        curves: _,                    // `curves`, with the definitions they name
        curve_defs: _,
        faces: _,
        solids: _,
        surfaces: _,
        motions: _,
        envelopes: _,
        meshings: _,
        traced: _,
        reversed: _,                  // `arcs`
        duals: _,                     // `duals`
        set_uses: _,                  // `set_uses`, once the constraints are in
        twins: _,                     // `twins`
        constraints: _,               // stated rows by `constraints`; intrinsic rows derived from
                                      // the fields copied (`along`), by `Sketch::derive_all`
        placements: _,                // `constraints`
        rates: _,                     // `rates`
        held: _,                      // `document`, `held_reads`
        limits: _,
        materials: _,                 // `document`
        units: _,                     // `document`, a rebuild's alone
        presentation: _,
        branches: _,                  // `choices`
        orientations: _,
        turns: _,                     // `turns_and_mirrors`
        mirrors: _,
        derived: _,                   // `pictures`
        // minted again by the destination as what reads them comes
        params: _,                    // by each constructor, valued from the source's
        zero: _,                      // `Sketch::origin_param`, for the first axis
        lifts: _,                     // `memberships` (`lift_point`)
        ties: _,                      // `add_quiet`, from the names `owned_arg` gives
        free_vars: _,                 // the same, and `expr::evaluate`
        free_dimensions: _,
        variational: _,               // `settle_variational`
        leasts: _,                    // read again where the whole drawing is solved
        next_cid: _,                  // `add_quiet`: a copy's constraints are its own
        // left behind on purpose
        carried: _,                   // as `Constraint::carried`, the walk has never carried
                                      // it (`solid::family::part_of` frees both itself)
        declared: _,                  // the source's alone (parameters.md)
        varied: _,                    // `expr::evaluate`
        parameters: _,
        beams: _,                     // the source's alone (analysis.md, S1)
        scenarios: _,
        measured: _,
        panels: _,                    // the source's alone, as a beam is (developables.md)
        meshed: _,                    // compiled with the rows the source alone carries
        meshed_at: _,
        read_at: _,                   // where the elaboration of the other read its solids
        stepped_from: _,              // and where it began to step its families
        rounds: _,                    // the elaborator's, derived and never saved
        rigid: _,                     // a seat's copy's alone (`program::mated`), never saved
        distributed: _,               // an export's copy's alone (`solid::distributed`)
        standing: _,                  // presentation of an instant, never written
        hidden: _,                    // view state the front end sets on every drawing
        kinds: _,
        shown_anyway: _,
        opened: _,
        on_parts: _,
        cut: _,
        caches: _,                    // compiled artefacts, worked out again
        field_surfaces: _,            // a host's, supplied against the drawing it read
        field_meshing: _,
        style_epoch: _,               // a binding's cache keys, counted afresh
        shape_epoch: _,
        // not carried, though each names entities: gaps, not choices — a copy goes without them
        rides: _,
        solid_claims: _,
        clear_among: _,
        solid_bearings: _,
        on_faces: _,
        face_touches: _,
        plane_names: _,
        spline_traced: _,
        walked_back: _,               // `arcs`, in a plane; a gap for one in space
    } = sk;
}

/// **Where a walk lands.**  A sketch of its own, which the rebuild makes whole — the source's
/// unit, its presentation, its root choices — or a document it is added to, moved by an offset,
/// onto the planes that document already has.  Said by the caller, never guessed from what the
/// destination holds: a paste into an empty document is still a paste, in that document's unit.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Landing {
    Fresh,
    Onto { offset: (f64, f64) },
}

/// The entities of `src` that `keep` accepts, and every constraint over them but those `drop`
/// names, as a sketch of their own — and where each went.
///
/// `keep` is the caller's word on each entity; what an entity cannot be without is the walk's
/// (a line goes with its points, a face with its edges and plane, a solid with its term), so a
/// caller says only what it removes or keeps itself, and the rest follows.
pub fn rebuild(src: &Sketch, keep: &dyn Fn(EntRef) -> bool, drop: &[u32])
    -> (Sketch, Renumbering) {
    let mut dst = Sketch::new();
    let r = Walk::new(&mut dst, src, keep, drop, Landing::Fresh).run();
    (dst, r)
}

/// Everything in `src` added to `dst`, moved by `offset`, and where each went.  A plane `dst`
/// already has, held where `src`'s is held and facing the same way, *is* that plane: what was
/// drawn in it is drawn in it again.  Nothing is converted — `paste` is what converts units.
pub fn graft_onto(dst: &mut Sketch, src: &Sketch, offset: (f64, f64)) -> Renumbering {
    Walk::new(dst, src, &|_| true, &[], Landing::Onto { offset }).run()
}

/// Whether `e` comes along with a walk that has made every kind but the curves traced in space,
/// which come where all they are written over does.
fn comes(sk: &Sketch, keep: &dyn Fn(EntRef) -> bool, r: &Renumbering, e: EntRef) -> bool {
    match e.kind {
        EntKind::Traced => keep(e) && sk.children(e).into_iter().all(|c| comes(sk, keep, r, c)),
        _ => r.ent(e).is_some(),
    }
}

/// The walk: one pass per kind, in the order each kind's references need — a kind is made after
/// every kind it may name — and then everything that names entities: roles, duals, the
/// constraints, rates, held numbers, twins, root choices, turns, mirrors and pictures.
struct Walk<'a> {
    dst: &'a mut Sketch,
    src: &'a Sketch,
    keep: &'a dyn Fn(EntRef) -> bool,
    drop: &'a [u32],
    landing: Landing,
    /// Whether what is kept is closed under what it is made of and what is stated of it
    /// (`Part::around_all`): a piece of the same drawing, where what a followed curve was lowered
    /// to still says what it said.
    whole: bool,
    r: Renumbering,
    /// Each source plane that is one of the destination's (`graft_onto`).
    reuse: Vec<Option<usize>>,
}

impl<'a> Walk<'a> {
    fn new(dst: &'a mut Sketch, src: &'a Sketch, keep: &'a dyn Fn(EntRef) -> bool,
           drop: &'a [u32], landing: Landing) -> Walk<'a> {
        let reuse = vec![None; src.frames.len()];
        Walk { dst, src, keep, drop, landing, whole: false, r: Renumbering::new(), reuse }
    }

    fn run(mut self) -> Renumbering {
        ledger(self.src);
        self.document();
        self.reuse_planes();
        self.points();
        self.lines();
        self.circles();
        self.arcs();
        self.splines();
        self.axes_and_planes();
        self.rounds();
        self.memberships();
        // curves last of what a curve may name: a curve's arguments may be of any kind above
        self.curves();
        self.faces();
        self.motions();
        self.joints();
        // traced bodies before the solids: a face family's section may be one's edge (a sheet's row
        // at the number it runs over)
        self.traced();
        self.developments();
        self.solids();
        self.surfaces();
        self.envelopes();
        self.meshings();
        // every entity is renumbered: what names one reads the whole table from here
        self.roles();
        let duals = self.duals();
        let expr = self.constraints(&duals);
        self.set_uses();
        self.along();
        self.rates();
        self.held_reads();
        self.twins();
        if expr {
            expr::evaluate(self.dst);
        }
        self.choices();
        self.turns_and_mirrors();
        self.pictures();
        self.r.duals = duals;
        // every owner's rows, from the fields the walk copied: those no constructor derived as it
        // copied (a round's, a development's) and any a later field changed
        self.dst.derive_all();
        self.dst.settle_turns();
        // each free curve's energy, its pegs and its definition, read again from what came (#144)
        self.dst.settle_variational();
        self.r
    }

    /// What the document is as a whole: a rebuild keeps the document it came from — which is
    /// what makes a clipboard say what its numbers are in, and `paste` able to convert them —
    /// and both bring the materials and the running numbers the destination lacks.
    fn document(&mut self) {
        let (src, dst) = (self.src, &mut *self.dst);
        if self.landing == Landing::Fresh {
            dst.units = src.units;
            dst.presentation = src.presentation.clone();
        }
        // the materials the solids name (#510 P3), by name: a paste brings those the document
        // lacks
        for (name, m) in &src.materials {
            dst.materials.entry(name.clone()).or_insert_with(|| m.clone());
        }
        // and the numbers with limits its dimensions may read (#1898)
        for (name, l) in &src.limits {
            dst.limits.entry(name.clone()).or_insert_with(|| l.clone());
        }
        // what each unknown was declared as, which a row's text over it is worked out by
        // (`p distance(v + 0mm) q`): without it the text comes to nothing and its row keeps the
        // last number, holding what the drawing leaves free
        if self.whole {
            dst.declared = src.declared.clone();
        }
        // a face family's running numbers, before any contact pinned to one is added (#243 L1)
        for (name, h) in &src.held {
            if !dst.held.contains_key(name) {
                dst.hold(name, src.params[h.param as usize].value, h.dim);
            }
        }
    }

    /// A paste onto a plane the document already has: one held where the clipboard's is held and
    /// facing the same way *is* that plane, so what was drawn in it is drawn in it again and no
    /// second plane stands on the first; its axes and its origin are the document's.
    fn reuse_planes(&mut self) {
        let (src, dst) = (self.src, &*self.dst);
        if self.landing == Landing::Fresh {
            return;
        }
        let same = |a: [f64; 3], b: [f64; 3]| (0..3).all(|k| (a[k] - b[k]).abs() < 1e-9);
        for (i, r) in self.reuse.iter_mut().enumerate() {
            if !(self.keep)(EntRef::frame(i)) || !src.plane_fixed(i)
                || src.frames[i].chart.is_none()
            {
                continue;
            }
            let b = src.basis(i);
            let planar = src.frames[i].planar();
            *r = dst.charted().into_iter().find(|&j| {
                let c = dst.basis(j);
                dst.frames[j].planar() == planar && dst.plane_fixed(j)
                    && same(b.u, c.u) && same(b.v, c.v) && same(b.o, c.o)
            });
        }
    }

    fn points(&mut self) {
        let (src, dst, r) = (self.src, &mut *self.dst, &mut self.r);
        let offset = match self.landing {
            Landing::Fresh => (0.0, 0.0),
            Landing::Onto { offset } => offset,
        };
        // a reused plane's origin is the document's plane's
        let reused_origin: BTreeMap<usize, usize> = self.reuse.iter().enumerate()
            .filter_map(|(i, r)| r.map(|j| (src.frames[i].origin as usize,
                                            dst.frames[j].origin as usize)))
            .collect();
        r.open(EntKind::Point, src.points.len());
        let base = dst.points.len();
        let mut keep_pts = Vec::new();
        for i in 0..src.points.len() {
            if let Some(&o) = reused_origin.get(&i) {
                r.set(EntRef::point(i), o);
            } else if (self.keep)(EntRef::point(i)) {
                r.set(EntRef::point(i), base + keep_pts.len());
                keep_pts.push(i);
            }
        }
        for i in keep_pts {
            let (x, y) = src.point_xy(i);
            let n = dst.point(x + offset.0, y + offset.1, src.point_fixed(i),
                              &format!("p{}", dst.points.len()));
            if let Some(z) = src.points[i].z {
                dst.give_place(n, src.params[z as usize].value);
            }
            // each number held as the source holds it: a point held in one coordinate alone (an
            // arc's start on its plane's `u`, the gauge of the plane it is drawn in, #363 S6)
            for (a, b) in src.point_all_params(i).into_iter().zip(dst.point_all_params(n)) {
                dst.params[b as usize].fixed = src.params[a as usize].fixed;
            }
            debug_assert_eq!(r.point(i), Some(n));
            r.made(EntRef::point(i), n);
        }
    }

    fn lines(&mut self) {
        let (src, dst, r) = (self.src, &mut *self.dst, &mut self.r);
        r.open(EntKind::Line, src.lines.len());
        for (i, l) in src.lines.iter().enumerate() {
            if !(self.keep)(EntRef::line(i)) {
                continue;
            }
            let (Some(p1), Some(p2)) = (r.point(l.p1 as usize), r.point(l.p2 as usize)) else {
                continue;
            };
            let ni = dst.line(p1, p2);
            dst.lines[ni].class = l.class.clone();
            r.made(EntRef::line(i), ni);
        }
    }

    fn circles(&mut self) {
        let (src, dst, r) = (self.src, &mut *self.dst, &mut self.r);
        r.open(EntKind::Circle, src.circles.len());
        for (i, c) in src.circles.iter().enumerate() {
            if !(self.keep)(EntRef::circle(i)) {
                continue;
            }
            // its plane in space comes once the planes have (`rounds`)
            let crate::model::CircleE { center, radius, class, round: _ } = c;
            let Some(centre) = r.point(*center as usize) else { continue };
            let ni = dst.circle(centre, src.params[*radius as usize].value, "");
            let rp = dst.circles[ni].radius as usize;
            dst.params[rp].fixed = src.params[*radius as usize].fixed;
            dst.circles[ni].class = class.clone();
            r.made(EntRef::circle(i), ni);
        }
    }

    fn arcs(&mut self) {
        let (src, dst, r) = (self.src, &mut *self.dst, &mut self.r);
        r.open(EntKind::Arc, src.arcs.len());
        for (i, a) in src.arcs.iter().enumerate() {
            if !(self.keep)(EntRef::arc(i)) {
                continue;
            }
            // its plane in space comes once the planes have (`rounds`)
            let crate::model::ArcE { center, start, end, radius, class, round: _ } = a;
            let point = |p: &u32| r.point(*p as usize);
            let (Some(c), Some(st), Some(e)) = (point(center), point(start), point(end))
            else {
                continue;
            };
            let ni = dst.arc(c, st, e, "");
            let rp = dst.arcs[ni].radius as usize;
            dst.params[rp].value = src.params[*radius as usize].value;
            dst.params[rp].fixed = src.params[*radius as usize].fixed;
            dst.arcs[ni].class = class.clone();
            // drawn from its end for its sense, it still reads its ends as written (#573)
            if src.arc_reversed(i) {
                dst.reversed.insert(ni as u32);
            }
            // and one in a plane a chain walks from its end still runs from there (#528)
            if src.walked_back.contains(&(i as u32)) && src.arcs[i].round.is_none() {
                dst.walked_back.insert(ni as u32);
            }
            r.made(EntRef::arc(i), ni);
        }
    }

    fn splines(&mut self) {
        let (src, dst, r) = (self.src, &mut *self.dst, &mut self.r);
        r.open(EntKind::Spline, src.splines.len());
        for (i, sp) in src.splines.iter().enumerate() {
            if !(self.keep)(EntRef::spline(i)) {
                continue;
            }
            // the control points that came along, and the ones that did not: a curve that has
            // lost some is shortened, one interior knot going with each, and only dies when too
            // few are left to draw with
            let (mut ctrl, mut gone) = (Vec::new(), Vec::new());
            for (k, &c) in sp.ctrl.iter().enumerate() {
                match r.point(c as usize) {
                    Some(n) => ctrl.push(n),
                    None => gone.push(k),
                }
            }
            // with nothing gone this gives back the knots unchanged, so there is no case to
            // split; a weight goes with its control point
            let knots = crate::curve::knots_without(&sp.knots, &gone, ctrl.len());
            let weights = sp.weights.as_ref().map(|w| {
                w.iter().enumerate().filter(|(k, _)| !gone.contains(k)).map(|(_, &x)| x).collect()
            });
            let Some(ni) = dst.spline_weighted(&ctrl, Some(knots), weights) else { continue };
            dst.splines[ni].class = sp.class.clone();
            // the edges it runs between, where both came along: else its weights stay as they stood
            dst.splines[ni].beside = sp.beside.and_then(|[a, b]| Some([r.ent(a)?, r.ent(b)?]));
            r.made(EntRef::spline(i), ni);
        }
    }

    /// The axes, each its own: a direction, its fixed flags and its place — but a reused plane's,
    /// which are the document's plane's — and the planes over them.  A place is given once every
    /// plane stands, as the document's own construction gives it.
    fn axes_and_planes(&mut self) {
        let (src, dst, r) = (self.src, &mut *self.dst, &mut self.r);
        r.open(EntKind::Axis, src.axes.len());
        for (i, reused) in self.reuse.iter().enumerate() {
            if let Some(j) = reused {
                r.set(EntRef::axis(src.frames[i].u as usize), dst.frames[*j].u as usize);
                r.set(EntRef::axis(src.frames[i].v as usize), dst.frames[*j].v as usize);
            }
        }
        let mut places = Vec::new();
        for (i, a) in src.axes.iter().enumerate() {
            if !(self.keep)(EntRef::axis(i)) || r.ent(EntRef::axis(i)).is_some() {
                continue;
            }
            let value = |q: u32| src.params[q as usize].value;
            let ni = dst.axis_restored(a.d.map(value), a.d.map(|q| src.params[q as usize].fixed),
                                       a.class.clone());
            let held = a.a.map(|q| src.params[q as usize].fixed);
            places.push((ni, a.a.map(value), held));
            r.made(EntRef::axis(i), ni);
        }
        r.open(EntKind::Frame, src.frames.len());
        for (i, f) in src.frames.iter().enumerate() {
            if let Some(j) = self.reuse[i] {
                r.set(EntRef::frame(i), j);
                continue;
            }
            if !(self.keep)(EntRef::frame(i)) {
                continue;
            }
            // a frame declared bare comes as it is, owning nothing (#383)
            let Some(p) = f.chart.as_ref() else {
                dst.frames.push(crate::model::FrameE { class: f.class.clone(),
                                                       ..crate::model::FrameE::bare() });
                r.made(EntRef::frame(i), dst.frames.len() - 1);
                continue;
            };
            let axis = |a: u32| r.ent(EntRef::axis(a as usize)).map(EntRef::i);
            // every field of the chart, each copied or renumbered: its rows are derived from them —
            // its axes along drawn lines and the point it stands at once the stated rows are in,
            // as the elaborator sets them (`along`)
            let crate::model::Chart { u, v, o, origin, normal, planar, place, square, along: _,
                                      stands_at: _ } = p;
            let (Some(u), Some(v), Some(origin)) = (axis(*u), axis(*v), r.point(*origin as usize))
            else {
                continue;
            };
            // a datum stands at its frame's place where that came (#542), else at one of its own
            let of = match place {
                crate::model::Place::Of(g) => r.ent(EntRef::frame(*g as usize))
                    .map(EntRef::i).filter(|&g| dst.frames[g].chart.is_some()),
                crate::model::Place::Own => None,
            };
            let ni = match of {
                Some(g) => dst.datum_restored(u, v, g, origin, f.class.clone()),
                None => dst.plane_restored(u, v, o.map(|k| src.params[k as usize].value),
                                           o.map(|k| src.params[k as usize].fixed), origin,
                                           f.class.clone()),
            };
            if !planar {
                dst.spatial_chart(ni);
            }
            if *square {
                dst.square_chart(ni);
            }
            let normal = normal.and_then(axis);
            r.made(EntRef::frame(i), ni);
            // its normal, where it came along too
            if let Some(n) = normal {
                dst.stand_normal(ni, n);
            }
        }
        for (ni, a, held) in places {
            dst.place_restored(ni, a, held);
        }
    }

    /// Each plane's axes held along the drawn lines that came, through the points that did, and
    /// the point it stands at (#535, #819): set once the stated rows are in, where the elaborator
    /// sets them, and its rows derived again.
    fn along(&mut self) {
        let (src, dst, r) = (self.src, &mut *self.dst, &self.r);
        for (i, f) in src.frames.iter().enumerate() {
            let Some(c) = f.chart.as_ref() else { continue };
            if self.reuse[i].is_some() || (c.along == [None; 2] && c.stands_at.is_none()) {
                continue;
            }
            let Some(ni) = r.ent(EntRef::frame(i)).map(EntRef::i) else { continue };
            let map = |e| r.ent(e);
            let chart = dst.frames[ni].chart.as_mut().expect("charted");
            chart.along = c.along.map(|a| a.and_then(|a| a.remapped(&map)));
            chart.stands_at =
                c.stands_at.and_then(|p| crate::model::renumbered(&map, EntKind::Point, p));
            dst.derive(crate::model::Owner::Frame(ni as u32));
        }
    }

    /// An arc's or a circle's plane in space (#363 S6), where everything it names came along.
    fn rounds(&mut self) {
        let (src, dst, r) = (self.src, &mut *self.dst, &self.r);
        let rounded = (0..src.arcs.len()).map(EntRef::arc)
            .chain((0..src.circles.len()).map(EntRef::circle));
        for e in rounded {
            if let (Some(round), Some(to)) = (src.round(e), r.ent(e)) {
                *dst.round_mut(to).expect("an arc or a circle") = round.remapped(&|e| r.ent(e));
            }
        }
    }

    /// A membership follows its plane across, and a plane that did not come — deleted, or
    /// missing a point — takes the memberships that named it with it.  A hidden point comes with
    /// the point it lifts, seeded where that point lifts to now.
    fn memberships(&mut self) {
        let (src, dst, r) = (self.src, &mut *self.dst, &self.r);
        for i in 0..src.points.len() {
            let Some(ni) = r.point(i) else { continue };
            if let Some(p) = src.plane_of(i) {
                dst.set_plane(ni, r.ent(EntRef::frame(p)).map(EntRef::i));
            }
            // and a point drawn in a spatial frame's chart, its three numbers kept (#383)
            if let Some(f) = src.points[i].chart {
                if let Some(g) = r.ent(EntRef::frame(f as usize)).map(EntRef::i).filter(|&g| {
                    !dst.frames[g].planar() && dst.frames[g].chart.is_some()
                        && dst.frames[g].origin as usize != ni
                }) {
                    dst.draw_in_chart(ni, g);
                }
            }
        }
        for l in &src.lifts {
            if let Some(ni) = r.point(l.point as usize) {
                dst.lift_point(ni);
            }
        }
    }

    /// The *definition* travels with a curve — a document that came apart from the curve family
    /// it is written in would be a document that cannot be drawn — and a free curve's length is
    /// its own number, which comes as a circle's radius does.
    fn curves(&mut self) {
        let (src, dst, r) = (self.src, &mut *self.dst, &mut self.r);
        r.open(EntKind::Curve, src.curves.len());
        for (i, cv) in src.curves.iter().enumerate() {
            if !(self.keep)(EntRef::new(EntKind::Curve, i)) {
                continue;
            }
            // a trim is minted after the curve it trims, so that curve's place is already known
            let Some(moved) = cv.remapped(&|e| r.ent(e)) else { continue };
            let def = &src.curve_defs[cv.def as usize];
            // a rail laid flat is read off its panel: it goes where the panel's rails and its home
            // do, which are named again once every kind they may be is made (`developments`)
            if let crate::model::CurveBody::Developed(dev) = &def.body {
                if !dev.stands_on().all(|e| comes(src, self.keep, r, e)) {
                    continue;
                }
            }
            // a followed point's lowering is the whole drawing's (#398 A): it travels unlowered,
            // as drawn, until the document it lands in is elaborated again — but in a drag's part,
            // which holds every row it was lowered from and is solved as it is
            let kept = self.whole && moved.pose.len() == cv.pose.len();
            let lowered = matches!(def.body, crate::model::CurveBody::Followed(Some(_))) && !kept;
            let def = match lowered {
                true => crate::model::CurveDef {
                    name: format!("followed:{}", def.param),
                    columns: Vec::new(),
                    values: Vec::new(),
                    vars: Vec::new(),
                    body: crate::model::CurveBody::Followed(None),
                    ..def.clone()
                },
                false => def.clone(),
            };
            // a spline that came with fewer control points than it had is not the tool this profile was
            // built over (#70): the profile's columns are its, so it stays behind
            // and one cut by a followed point holds what that was lowered to, which stays behind
            if src.curve_through_followed(i) && !src.curve_followed(i) && !self.whole {
                continue;
            }
            if matches!(def.body, crate::model::CurveBody::Envelope(_)) {
                let columns: usize = moved.args.iter().map(|&e| dst.entity_params(e).len()).sum();
                if 1 + columns + moved.values.len() != def.vars.len() {
                    continue;
                }
            }
            // a laid rail's names its own panel, so it is no other curve's, whatever its name
            let shared = !matches!(def.body, crate::model::CurveBody::Developed(_));
            let named = dst.curve_defs.iter().position(|d| shared && d.name == def.name);
            let at = match named {
                Some(k) => k,
                None => {
                    dst.curve_defs.push(def);
                    dst.curve_defs.len() - 1
                }
            };
            // a lowered followed point carries none of what it was lowered to
            let (unknowns, values, pose) = match lowered {
                true => Default::default(),
                false => (moved.unknowns, moved.values, moved.pose),
            };
            let length = cv.length.map(|l| {
                let p = &src.params[l as usize];
                dst.param(p.value, p.fixed, &p.name) as u32
            });
            let turns = cv.turns.map(|t| t.map(|q| {
                let p = &src.params[q as usize];
                dst.param_scaled(p.value, p.fixed, &p.name, p.scale) as u32
            }));
            dst.curves.push(crate::model::CurveE { def: at as u32, unknowns, values, pose, length,
                                                   turns, ..moved });
            r.made(EntRef::new(EntKind::Curve, i), dst.curves.len() - 1);
        }
    }

    fn faces(&mut self) {
        let src = self.src;
        self.carry(EntKind::Face, &src.faces, |sk| &mut sk.faces, crate::model::FaceE::remapped);
    }

    /// A motion goes with what it is written over, as a constraint goes with its entities — and a
    /// motion written over motions with them, so the table is settled before any is made.
    fn motions(&mut self) {
        let src = self.src;
        self.carry_allocated(EntKind::Motion, &src.motions, |sk| &mut sk.motions,
                             crate::model::MotionE::remapped);
    }

    /// Each frame's joint (#383): its axis, its two numbers, and the node it was lowered to.
    fn joints(&mut self) {
        let (src, dst, r) = (self.src, &mut *self.dst, &self.r);
        for (i, f) in src.frames.iter().enumerate() {
            let (Some(j), Some(ni)) = (f.joint.as_ref(), r.ent(EntRef::frame(i))) else { continue };
            let ni = ni.i();
            if self.reuse[i].is_some() || dst.frames[ni].joint.is_some() {
                continue;
            }
            let Some(axis) = r.ent(EntRef::axis(j.axis as usize)) else { continue };
            let number = |dst: &mut Sketch, q: u32| {
                let p = &src.params[q as usize];
                dst.param(p.value, p.fixed, &p.name) as u32
            };
            let (ratio, advance) = (number(dst, j.ratio), number(dst, j.advance));
            let motion =
                j.motion.and_then(|m| crate::model::renumbered(&|e| r.ent(e), EntKind::Motion, m));
            dst.frames[ni].joint =
                Some(crate::model::Joint { axis: axis.idx, ratio, advance, motion });
            // a joint's numbers the solve finds are the frame's, renumbered with its joint
            if let (Some(m), Some(n)) = (motion, j.motion.map(|m| &src.motions[m as usize])) {
                dst.motions[m as usize].numbers = n.numbers.map(|_| [ratio, advance]);
            }
        }
    }

    /// Extent targets and Boolean operands may be forward references, including a cutter naming
    /// the body that subtracts it, so the table is settled before any solid is made.
    fn solids(&mut self) {
        let src = self.src;
        self.carry_allocated(EntKind::Solid, &src.solids, |sk| &mut sk.solids,
                             crate::model::SolidE::remapped);
    }

    fn surfaces(&mut self) {
        let src = self.src;
        self.carry(EntKind::Surface, &src.surfaces, |sk| &mut sk.surfaces,
                   crate::model::SurfaceE::remapped);
    }

    fn envelopes(&mut self) {
        let src = self.src;
        self.carry(EntKind::Envelope, &src.envelopes, |sk| &mut sk.envelopes,
                   crate::model::EnvelopeE::remapped);
    }

    /// Each laid rail's panel and home, by where they went (`curves` kept it where they did): last
    /// of the kinds a rail may be, a curve traced in space.
    fn developments(&mut self) {
        let (src, dst, r) = (self.src, &mut *self.dst, &self.r);
        for (i, cv) in src.curves.iter().enumerate() {
            let crate::model::CurveBody::Developed(dev) = &src.curve_defs[cv.def as usize].body
                else { continue };
            let Some(ni) = r.ent(EntRef::new(EntKind::Curve, i)) else { continue };
            let Some(dev) = dev.remapped(&|e| r.ent(e)) else { continue };
            let at = dst.curves[ni.i()].def as usize;
            dst.curve_defs[at].body = crate::model::CurveBody::Developed(dev);
        }
    }

    /// A traced body may be traced over one before it, so the table fills as it goes.
    fn traced(&mut self) {
        let src = self.src;
        self.carry(EntKind::Traced, &src.traced, |sk| &mut sk.traced,
                   crate::model::TracedE::remapped);
    }

    fn meshings(&mut self) {
        let src = self.src;
        self.carry(EntKind::Meshing, &src.meshings, |sk| &mut sk.meshings,
                   crate::model::MeshingE::remapped);
    }

    /// A kind made whole by its own `remapped`, each kept member in source order, the table
    /// filling as it goes: a member may name the kinds made before it and members before it.
    fn carry<T>(&mut self, kind: EntKind, items: &[T], into: fn(&mut Sketch) -> &mut Vec<T>,
                remapped: impl Fn(&T, &Remap) -> Option<T>) {
        self.r.open(kind, items.len());
        for (i, item) in items.iter().enumerate() {
            let e = EntRef::new(kind, i);
            if !(self.keep)(e) {
                continue;
            }
            let Some(item) = remapped(item, &|e| self.r.ent(e)) else { continue };
            let to = into(self.dst);
            to.push(item);
            self.r.made(e, to.len() - 1);
        }
    }

    /// A kind whose members may name each other forward too — a motion relative to a later
    /// motion, a cutter naming the body that subtracts it — so its table is settled before any
    /// member is made (`Renumbering::allocate`), and what settling it gave is what is made.
    fn carry_allocated<T>(&mut self, kind: EntKind, items: &[T],
                          into: fn(&mut Sketch) -> &mut Vec<T>,
                          remapped: impl Fn(&T, &Remap) -> Option<T>) {
        let keep = self.keep;
        let made = self.r.allocate(kind, into(self.dst).len(), |i| keep(EntRef::new(kind, i)),
                                   items.len(), |i, r| remapped(&items[i], &|e| r.ent(e)));
        for (i, item) in made.into_iter().enumerate() {
            let Some(item) = item else { continue };
            let to = into(self.dst);
            to.push(item);
            debug_assert_eq!(self.r.ent(EntRef::new(kind, i)).map(EntRef::i), Some(to.len() - 1));
            self.r.made(EntRef::new(kind, i), to.len() - 1);
        }
    }

    fn roles(&mut self) {
        for (&e, &roles) in &self.src.roles {
            if let Some(target) = self.r.ent(e) {
                self.dst.roles.insert(target, roles);
            }
        }
    }

    /// Each tangency's derivative, while its point and what moves it came along, with the
    /// geometry the use made that did (§6.21): source dual → destination dual.
    fn duals(&mut self) -> Vec<Option<usize>> {
        let (src, dst, r) = (self.src, &mut *self.dst, &self.r);
        src.duals.iter().map(|d| {
            let point = r.point(d.point)?;
            let toward = d.toward.remapped(&|e| r.ent(e))?;
            let owned = d.owned.iter().filter_map(|&e| r.ent(e)).collect();
            Some(dst.add_dual(point, toward, owned))
        }).collect()
    }

    /// The constraints the document states, each where every entity it names came along, and
    /// whether any is written as an expression (evaluated once, at the end: `add_quiet`).
    fn constraints(&mut self, duals: &[Option<usize>]) -> bool {
        let (src, dst, r) = (self.src, &mut *self.dst, &mut self.r);
        let mut expr = false;
        for c in src.user_constraints() {
            // a row the source alone carries reads what the walk does not copy (#510 S1)
            if self.drop.contains(&c.id) || c.kind.of_source() {
                continue;
            }
            // the destination allocates its own parameters: a Param index is this sketch's name
            // for one, and the pin rides along in the seed — or the name, where the unknown is
            // shared, so the contacts that owned one own one again
            let Some(nc) = c.remapped(&|e| r.ent(e), &|p| src.owned_arg(p), &|d| duals[d]) else {
                continue;
            };
            expr |= crate::expr::has_expr(&nc.args);
            let id = dst.add_quiet(nc);
            r.constraints.insert(c.id, id);
            if let Some(&place) = src.placements.get(&c.id) {
                dst.placements.insert(id, place);   // a dimension keeps where it was dragged to
            }
        }
        expr
    }

    /// Each use of a set, while its point, every point it says turns and all its body stated came
    /// along: a use short of a statement is of a larger set.
    fn set_uses(&mut self) {
        for u in &self.src.set_uses {
            let point = |p: u32| self.r.point(p as usize).map(|p| p as u32);
            let rows = u.rows.iter().map(|id| self.r.constraints.get(id).copied()).collect();
            let turns = u.turns.iter()
                .map(|(t, ccw)| Some(([point(t[0])?, point(t[1])?, point(t[2])?], *ccw))).collect();
            let made = u.made.iter().map(|&e| self.r.ent(e)).collect();
            if let (Some(point), Some(rows), Some(turns), Some(made)) =
                (point(u.point), rows, turns, made)
            {
                let u = crate::model::SetUse { point, rows, turns, made, ..u.clone() };
                self.dst.set_uses.push(u);
            }
        }
    }

    fn rates(&mut self) {
        for row in &self.src.rates {
            if let Some(row) = row.remapped(&|e| self.r.ent(e)) {
                self.dst.rates.push(row);
            }
        }
    }

    /// A held number that reads the geometry reads the copy of it, where that came along.
    fn held_reads(&mut self) {
        for (name, h) in &self.src.held {
            let reads = h.reads.and_then(|(e, f)| Some((self.r.ent(e)?, f)));
            if let Some(d) = self.dst.held.get_mut(name) {
                d.reads = reads;
            }
        }
    }

    /// Each twin that came along with its point, tied again after the relations (§6.7): its rows
    /// are derived with every other owner's.
    fn twins(&mut self) {
        for (&p, ts) in &self.src.twins {
            let Some(p) = self.r.point(p) else { continue };
            for &t in ts {
                if let Some(t) = self.r.point(t) {
                    self.dst.tie_twin(p, t);
                }
            }
        }
    }

    /// Recorded root choices are keyed by sketch point index; grafting renumbers points, so the
    /// keys travel with them.  One naming a point that did not come is dropped — replaying it
    /// would apply a chirality to whatever triangle inherited those indices.  The choices the
    /// document states travel alike (#157).
    fn choices(&mut self) {
        let (src, dst, r) = (self.src, &mut *self.dst, &self.r);
        let choices =
            [(&src.branches, &mut dst.branches), (&src.orientations, &mut dst.orientations)];
        for (from, to) in choices {
            for (k, &v) in from {
                match decompose::branch_key_points(k) {
                    None => {
                        if self.landing == Landing::Fresh {
                            to.insert(k.clone(), v);   // not a triangle: nothing to renumber
                        }
                    }
                    Some(pts) => {
                        let mapped: Option<Vec<usize>> = pts.iter().map(|&p| r.point(p)).collect();
                        if let Some(m) = mapped {
                            // renumbering can reorder the three, and the sign is read against
                            // the key's own order — so it is re-recorded rather than carried
                            let (k, v) = decompose::branch_record([m[0], m[1], m[2]], v >= 0);
                            to.insert(k, v);
                        }
                    }
                }
            }
        }
    }

    /// A ring's turns and a mirrored instance's images, each where everything it names came.
    fn turns_and_mirrors(&mut self) {
        let map = |e| self.r.ent(e);
        for t in &self.src.turns {
            if let Some(t) = t.remapped(&map) {
                self.dst.turn(t);
            }
        }
        for m in &self.src.mirrors {
            if let Some(m) = m.remapped(&map) {
                self.dst.mirror(m);
            }
        }
    }

    /// The pictures the document asks for (§6.11), each with its body and its planes.
    fn pictures(&mut self) {
        for d in &self.src.derived {
            if let Some(d) = d.remapped(&|e| self.r.ent(e)) {
                self.dst.derived.push(d);
            }
        }
    }
}

/// Copy of the sketch with the given entities/constraints removed, plus everything that depends on
/// a removed entity.  Deletion by rebuild — simple, and keeps `Sketch`'s invariants trivially true.
pub fn without(sk: &Sketch, entities: &[EntRef], constraints: &[u32]) -> Sketch {
    removed(sk, entities, constraints).0
}

fn removed(sk: &Sketch, entities: &[EntRef], constraints: &[u32]) -> (Sketch, Renumbering) {
    let dead: Vec<EntRef> = entities.to_vec();
    // An entity survives while enough of its children do.  For a line, a circle or an arc that
    // is all of them, which is the old rule; a spline is defined by a list, so losing one
    // control point shortens the curve rather than deleting it.
    let alive = |e: EntRef| {
        if dead.contains(&e) {
            return false;
        }
        // a plane's origin is the plane's, and goes with it
        if e.kind == EntKind::Point {
            if let Some(pl) = sk.plane_of_origin(e.i()) {
                if dead.contains(&EntRef::frame(pl)) {
                    return false;
                }
            }
        }
        let kids = sk.children(e);
        kids.iter().filter(|c| !dead.contains(c)).count() >= sk.min_children(e, &kids)
    };
    rebuild(sk, &alive, constraints)
}

/// The selection as a sketch of its own: every entity picked, the points that define it, and
/// every constraint all of whose entities came along.  Copying is keeping, which is deleting
/// everything else — so it goes through the same rule, and a constraint that survives a copy is
/// exactly one that would have survived deleting the rest.
pub fn copy(sk: &Sketch, entities: &[EntRef]) -> Sketch {
    copied(sk, entities).0
}

/// `copy`, and where each entity went.
pub fn copied(sk: &Sketch, entities: &[EntRef]) -> (Sketch, Renumbering) {
    let mut keep = BTreeSet::new();
    let mut pending = entities.to_vec();
    while let Some(e) = pending.pop() {
        if !keep.insert(e) { continue; }
        pending.extend(sk.children(e));
        if e.kind == EntKind::Point {
            if let Some(p) = sk.frame_drawn_in(e.i()) { pending.push(EntRef::frame(p)); }
        }
    }
    let mut candidates = sk.primitives();
    for kind in [EntKind::Curve,EntKind::Face,EntKind::Solid,EntKind::Surface,EntKind::Motion,EntKind::Envelope,EntKind::Meshing] {
        candidates.extend((0..sk.count(kind)).map(|i| EntRef::new(kind,i)));
    }
    let drop: Vec<EntRef> = candidates.into_iter().filter(|e| !keep.contains(e)).collect();
    removed(sk, &drop, &[])
}

/// Add everything in `clip` to `sk`, moved by (dx, dy), and return what that made.  The pasted
/// geometry brings its own constraints and nothing else: it is not joined to what is already
/// there, so it can be put where it belongs before being tied down.
/// Paste a figure in, **converting it** where the two documents are in different units.
///
/// A figure copied out of a drawing in inches and pasted into one in millimetres is the same
/// figure, and 2 inches is 50.8 mm: converting is what keeps it so.  The scaling is on a copy of
/// the clipboard, so a clipboard may be pasted into any number of documents and is unchanged by
/// each.  A document that says nothing about its unit is in millimetres, and is converted as
/// one; two in the same unit are not scaled.
pub fn paste(sk: &mut Sketch, clip: &Sketch, dx: f64, dy: f64) -> Vec<EntRef> {
    let scaled;
    let clip = match (clip.units.mm_per(), sk.units.mm_per()) {
        (from, to) if from != to => {
            let mut s = clip.clone();
            s.rescale(from / to);
            scaled = s;
            &scaled
        }
        _ => clip,
    };
    graft_onto(sk, clip, (dx, dy)).pairs().iter().map(|&(_, made)| made).collect()
}

/// The part of a sketch one gesture can move, as a sketch of its own.
///
/// Dragging a point can only move what is connected to it: the entities it belongs to, what
/// shares their points, what a constraint ties to those — and nothing past a fixed entity,
/// which does not move whatever is done on its other side.  Everything else in the document is
/// unaffected by the drag, so it is not worth compiling, decomposing or solving for it; a drag
/// on a sketch of many separate figures costs what the one figure costs.
///
/// The part is made by the same rebuild walk as deletion, copying and pasting (`graft`), so it is
/// an ordinary sketch: the plan and the systems are built on it unchanged, and the gesture writes
/// the moved parameters back through `write_back`.  Point indices differ between the two, so the
/// things a drag exchanges with its caller by point index — guard triangles, recorded flips,
/// branch keys — go through `point_in` / `point_out`.
pub struct Part {
    pub sketch: Sketch,
    /// part point index → document point index
    to_doc: Vec<usize>,
    /// (part param, document param) for every parameter of the part
    params: Vec<(usize, usize)>,
    /// document → part, for every entity and constraint that came along
    r: Renumbering,
}

/// Whether `e` is worked out from other geometry as the drawing stands, by a definition or a
/// motion rather than by the numbers of the points it is drawn between.
fn worked_out(e: EntRef) -> bool {
    matches!(e.kind, EntKind::Curve | EntKind::Traced | EntKind::Motion | EntKind::Surface
        | EntKind::Envelope | EntKind::Meshing | EntKind::Solid | EntKind::Face)
}

/// **What each thing of a drawing is made of**, as a part must count it: its children, and what a
/// curve reads besides them — the panel and the home a laid rail is laid from (#645), and the
/// entities a curve's pose is read off, which for a followed point are all the drawing moves with
/// it (#398 A).
struct Made {
    /// The entity whose number each unknown of a body followed in space is.
    owner: BTreeMap<u32, EntRef>,
}

impl Made {
    fn of(sk: &Sketch) -> Made {
        let mut owner = BTreeMap::new();
        if sk.traced.iter().any(|t| !t.pose.is_empty()) {
            for e in sk.primitives() {
                for p in sk.own_params(e) {
                    owner.insert(p, e);
                }
            }
            for l in &sk.lifts {
                owner.extend(l.x.iter().map(|&p| (p, EntRef::point(l.point as usize))));
            }
        }
        Made { owner }
    }

    fn over(&self, sk: &Sketch, e: EntRef) -> Vec<EntRef> {
        let mut out = sk.children(e);
        match e.kind {
            EntKind::Curve => {
                let cv = &sk.curves[e.i()];
                if let crate::model::CurveBody::Developed(d) = &sk.curve_defs[cv.def as usize].body {
                    out.extend(d.stands_on());
                }
                out.extend(cv.pose.iter().map(|&(e, _)| e));
            }
            EntKind::Traced => {
                out.extend(sk.traced[e.i()].pose.iter().filter_map(|p| self.owner.get(p).copied()));
            }
            // a curve between an arc and another edge is weighed by the arc (0.379)
            EntKind::Spline => out.extend(sk.splines[e.i()].beside.into_iter().flatten()),
            _ => {}
        }
        out
    }

    /// Whether `all` holds of everything `e` is worked out from.
    fn every_leaf(&self, sk: &Sketch, e: EntRef, all: &dyn Fn(EntRef) -> bool) -> bool {
        let (mut queue, mut seen) = (vec![e], BTreeSet::from([e]));
        while let Some(e) = queue.pop() {
            for c in self.over(sk, e) {
                if !worked_out(c) && !(all(c) && sk.children(c).into_iter().all(all)) {
                    return false;
                }
                if worked_out(c) && seen.insert(c) {
                    queue.push(c);
                }
            }
        }
        true
    }
}

impl Part {
    /// The part around `seed`.  A fixed entity is a wall: it comes along (a constraint naming
    /// it must keep all of its entities) but nothing is reached through it.
    pub fn around(sk: &Sketch, seed: EntRef) -> Part {
        Part::around_all(sk, &[seed])
    }

    /// The part around every one of `seeds` — a face family's station, from its face's edges
    /// (`solid::family`); a face among them comes along when its edges do.
    pub fn around_all(sk: &Sketch, seeds: &[EntRef]) -> Part {
        let prims = sk.primitives();
        // who contains a point, and which constraints name an entity
        let mut parents: Vec<Vec<EntRef>> = vec![Vec::new(); sk.points.len()];
        // a curve is no primitive, but it moves with the points it is written over — a free
        // curve's ends among them (#144)
        let curves = (0..sk.curves.len()).map(|i| EntRef::new(EntKind::Curve, i));
        for e in prims.iter().copied().chain(curves) {
            for c in sk.children(e).into_iter().filter(|c| c.kind == EntKind::Point) {
                parents[c.i()].push(e);
            }
        }
        let made = Made::of(sk);
        // Which constraints name an entity, and — because two dimensions written in terms of the
        // same free variable share an unknown, and two contacts pinned to one name own one, which
        // is as real a tie as a shared point — which of them read each unknown the document names.
        // The walk follows both, so a part that reaches one of a tied group reaches all of it.
        let unknowns: BTreeSet<u32> = sk.free_vars.values().copied().collect();
        let reads = |c: &Constraint| -> Vec<u32> {
            let places = c.aux_params().into_iter().map(|p| sk.tied_to(p).0);
            c.free.map(|f| f.param).into_iter()
                .chain(places.filter(|p| unknowns.contains(p)))
                .collect()
        };
        // what a statement names, the curve a bound is held all along among it (§9.6)
        let names = |c: &Constraint| -> Vec<EntRef> {
            c.entities().into_iter().chain(c.ranged.iter().flat_map(|r| [r.point, r.on])).collect()
        };
        let mut named: BTreeMap<EntRef, Vec<usize>> = BTreeMap::new();
        let mut by_free: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
        // A curve written over a number its drawn instance left unknown (a rod's length) has that
        // unknown as a column, so it is tied to the dimensions reading it just as they are to
        // each other, and a contact on the curve may move it.
        let free_param = |name: &String| sk.free_vars.get(name).copied();
        let mut curves_by_free: BTreeMap<u32, Vec<EntRef>> = BTreeMap::new();
        for (i, cv) in sk.curves.iter().enumerate() {
            for f in cv.unknowns.iter().filter_map(free_param) {
                curves_by_free.entry(f).or_default().push(EntRef::new(EntKind::Curve, i));
            }
        }
        let least = !crate::least::stated(sk).is_empty();
        for (ci, c) in sk.constraints.iter().enumerate() {
            // a claim constrains nothing, so it welds nothing: two figures a claim spans stay
            // two parts, and a drag of one costs the other nothing — nor does a bound (§9.6)
            // — but one that a `least` may stand on does (§9.13)
            if !c.states_rows() && !(least && c.bound.is_some() && !c.claim) {
                continue;
            }
            for e in names(c) {
                named.entry(e).or_default().push(ci);
            }
            for f in reads(c) {
                by_free.entry(f).or_default().push(ci);
            }
        }
        // a ring's turned copy moves with its representative and its centre, and they with it
        let mut turned: BTreeMap<EntRef, Vec<EntRef>> = BTreeMap::new();
        for tn in &sk.turns {
            for (a, b) in [(tn.copy, tn.rep), (tn.copy, tn.about)] {
                turned.entry(a).or_default().push(b);
                turned.entry(b).or_default().push(a);
            }
        }
        // as an image does with what it is the image of (#578)
        for m in &sk.mirrors {
            turned.entry(m.copy).or_default().push(m.rep);
            turned.entry(m.rep).or_default().push(m.copy);
        }
        // what a statement holds to through something worked out from other geometry — a rail laid
        // flat, a curve traced from the drawing as it moves, an envelope — moves with that
        // geometry: each such thing by what it is made of, all the way down
        let mut stood_on: BTreeMap<EntRef, Vec<EntRef>> = BTreeMap::new();
        let mut down: Vec<EntRef> = named.keys().copied().filter(|&e| worked_out(e)).collect();
        let mut seen: BTreeSet<EntRef> = down.iter().copied().collect();
        while let Some(e) = down.pop() {
            for c in made.over(sk, e) {
                stood_on.entry(c).or_default().push(e);
                if worked_out(c) && seen.insert(c) {
                    down.push(c);
                }
            }
        }
        let idle = sk.idle_places();
        // a plane is a wall when it cannot move: its axes held as well as where it stands
        let own_wall = |e: EntRef| match e.kind {
            EntKind::Frame => sk.plane_fixed(e.i()),
            // a plane's origin is held at its own (0, 0) and stands wherever the plane does: what
            // is tied to it moves with a plane that moves
            EntKind::Point if let Some(pl) = sk.plane_of_origin(e.i()) => sk.plane_fixed(pl),
            // a motion owns no number, and moves with what it is written over: its axes (#366)
            EntKind::Motion => false,
            _ => sk.entity_params(e).iter()
                .all(|p| sk.params[*p as usize].fixed || idle.contains(p)),
        };
        // and what is worked out from other geometry is one when all of that is
        let wall = |e: EntRef| own_wall(e)
            && (!worked_out(e) || made.every_leaf(sk, e, &own_wall));
        let mut keep: BTreeSet<EntRef> = BTreeSet::new();
        let mut followed: BTreeSet<u32> = BTreeSet::new();
        let mut queue = seeds.to_vec();
        keep.extend(seeds.iter().copied());
        // a tied group — the dimensions, contacts and curves reading one unknown — only has to be
        // opened once, however many of its members the walk arrives at
        let mut open = |f: u32, next: &mut Vec<EntRef>| {
            if followed.insert(f) {
                for &cj in by_free.get(&f).map(|v| v.as_slice()).unwrap_or(&[]) {
                    next.extend(names(&sk.constraints[cj]));
                }
                next.extend(curves_by_free.get(&f).map(|v| v.as_slice()).unwrap_or(&[]));
            }
        };
        while let Some(e) = queue.pop() {
            // a point comes with the plane it is drawn in, which places it in space — a held
            // point too, which is drawn there all the same — or the frame in space it is drawn in,
            // a placed instance's (#383): read without it, it stood in the world
            let drawn_in = (e.kind == EntKind::Point)
                .then(|| sk.frame_drawn_in(e.i()));
            if let Some(pl) = drawn_in.flatten() {
                if keep.insert(EntRef::frame(pl)) {
                    queue.push(EntRef::frame(pl));
                }
            }
            if wall(e) {
                // a held entity is followed no further, but it is rebuilt over what it is made of
                // — a held spline over its control points (#134) — and those are held with it, so
                // they stop here in turn, each with its plane.  A plane's own are kept below.
                // What is worked out from other geometry may own no parameter and is read over all
                // that, so a station standing on one keeps it too (#363 S1).
                let made_of = !sk.entity_params(e).is_empty() || worked_out(e);
                if e.kind != EntKind::Frame && made_of {
                    for c in made.over(sk, e) {
                        if keep.insert(c) {
                            queue.push(c);
                        }
                    }
                }
                continue;
            }
            let mut next = made.over(sk, e);
            next.extend(stood_on.get(&e).into_iter().flatten().copied());
            if e.kind == EntKind::Point {
                next.extend(parents[e.i()].iter().copied());
            }
            next.extend(turned.get(&e).map(|v| v.as_slice()).unwrap_or(&[]));
            if e.kind == EntKind::Curve {
                for f in sk.curves[e.i()].unknowns.iter().filter_map(free_param) {
                    open(f, &mut next);
                }
            }
            for &ci in named.get(&e).map(|v| v.as_slice()).unwrap_or(&[]) {
                next.extend(names(&sk.constraints[ci]));
                for f in reads(&sk.constraints[ci]) {
                    open(f, &mut next);
                }
            }
            for n in next {
                if keep.insert(n) {
                    queue.push(n);
                }
            }
        }
        // a plane is rebuilt over its axes and its origin, wherever the walk stopped at it
        for i in 0..sk.frames.len() {
            if keep.contains(&EntRef::frame(i)) {
                keep.extend(sk.children(EntRef::frame(i)));
            }
        }
        let mut sketch = Sketch::new();
        let kept = |e: EntRef| keep.contains(&e);
        let walk = Walk { whole: true, ..Walk::new(&mut sketch, sk, &kept, &[], Landing::Fresh) };
        let r = walk.run();
        let mut to_doc = vec![0; sketch.points.len()];
        for doc in 0..sk.points.len() {
            if let Some(p) = r.point(doc) {
                to_doc[p] = doc;
            }
        }
        let mut params = Vec::new();
        for &(doc, part) in r.pairs() {
            match doc.kind {
                // a primitive's own numbers, in the order both sketches list them
                EntKind::Point | EntKind::Line | EntKind::Circle | EntKind::Arc | EntKind::Spline
                | EntKind::Axis | EntKind::Frame => {
                    let pairs = sketch.entity_params(part).into_iter().zip(sk.entity_params(doc));
                    params.extend(pairs.map(|(a, b)| (a as usize, b as usize)));
                }
                // a free curve's length is its own number (#144)
                EntKind::Curve => {
                    if let (Some(a), Some(b)) = (sketch.curves[part.i()].length,
                                                 sk.curves[doc.i()].length) {
                        params.push((a as usize, b as usize));
                    }
                    if let (Some(a), Some(b)) = (sketch.curves[part.i()].turns,
                                                 sk.curves[doc.i()].turns) {
                        params.extend((0..2).map(|k| (a[k] as usize, b[k] as usize)));
                    }
                }
                _ => {}
            }
        }
        // and a constraint's own unknowns (a contact's place along its curve) with its copy's
        let copies: BTreeMap<u32, &Constraint> =
            sketch.constraints.iter().map(|c| (c.id, c)).collect();
        for c in &sk.constraints {
            let Some(copy) = r.constraint(c.id).and_then(|id| copies.get(&id)) else { continue };
            for (a, b) in copy.aux_params().into_iter().zip(c.aux_params()) {
                params.push((a as usize, b as usize));
            }
        }
        // and a hidden point moves with the view point it lifts
        for l in &sk.lifts {
            if let Some(k) = r.point(l.point as usize).and_then(|p| sketch.lift_of(p)) {
                for (x, y) in sketch.lifts[k].x.iter().zip(&l.x) {
                    params.push((*x as usize, *y as usize));
                }
            }
        }
        // an unknown a curve reads is a column of its rows, whether a row names it or no
        let read: BTreeSet<String> =
            sketch.curves.iter().flat_map(|c| c.unknowns.iter().cloned()).collect();
        for name in read {
            if let Some(&doc) = sk.free_vars.get(&name) {
                let mine = crate::expr::bind_free(&mut sketch, &name, 0.0);
                sketch.params[mine as usize].fixed = sk.params[doc as usize].fixed;
            }
        }
        // the named unknowns came along by name, each the part's own: it stands where the
        // document's does, not where it was declared to start
        for (name, &doc) in &sk.free_vars {
            if let Some(&mine) = sketch.free_vars.get(name) {
                sketch.params[mine as usize].value = sk.params[doc as usize].value;
                params.push((mine as usize, doc as usize));
            }
        }
        crate::expr::sync_free(&mut sketch);
        // and how a tangency's contact moves (§6.21), which its derivative rows solve for: column
        // by column of what it is read against, standing where the document has it
        let here: BTreeMap<usize, usize> = params.iter().map(|&(part, doc)| (doc, part)).collect();
        for (d, to) in sk.duals.iter().zip(&r.duals) {
            let Some(to) = to.map(|t| &sketch.duals[t].tangent) else { continue };
            for (&p, &doc) in &d.tangent {
                let mine = here.get(&(p as usize)).and_then(|&p| to.get(&(p as u32)));
                if let Some(&mine) = mine {
                    sketch.params[mine as usize].value = sk.params[doc as usize].value;
                    params.push((mine as usize, doc as usize));
                }
            }
        }
        let mut part = Part { sketch, to_doc, params, r };
        part.lower_traced(sk);
        let here: BTreeMap<u32, u32> =
            part.params.iter().map(|&(part, doc)| (doc as u32, part as u32)).collect();
        crate::least::carry(sk, &mut part.sketch, |p| here.get(&p).copied(),
                            |c| part.r.constraint(c));
        part
    }

    /// What the part's `least`s came to, said of the document it has just been written back to,
    /// where the part has all of them.
    pub(crate) fn leasts_out(&self, doc: &mut Sketch) {
        let ids = crate::least::stated(doc);
        let theirs: Vec<(u32, u32)> =
            doc.constraints.iter().filter_map(|c| Some((self.r.constraint(c.id)?, c.id))).collect();
        if ids.is_empty() || !ids.iter().all(|id| theirs.iter().any(|t| t.1 == *id)) {
            return;
        }
        let out: BTreeMap<u32, u32> =
            self.params.iter().map(|&(part, doc)| (part as u32, doc as u32)).collect();
        let theirs: BTreeMap<u32, u32> = theirs.into_iter().collect();
        crate::least::carry(&self.sketch, doc, |p| out.get(&p).copied(),
                            |c| theirs.get(&c).copied());
    }

    /// Each point followed in space with the body the drawing's moving part was lowered to for it
    /// (#398 F), which a rebuild leaves behind: a part holds all that part of the drawing.
    fn lower_traced(&mut self, sk: &Sketch) {
        if sk.traced.iter().all(|t| t.pose.is_empty()) {
            return;
        }
        let here: BTreeMap<u32, u32> =
            self.params.iter().map(|&(part, doc)| (doc as u32, part as u32)).collect();
        for (i, t) in sk.traced.iter().enumerate().filter(|(_, t)| !t.pose.is_empty()) {
            let Some(to) = self.r.ent(EntRef::new(EntKind::Traced, i)) else { continue };
            let pose: Option<Vec<u32>> = t.pose.iter().map(|p| here.get(p).copied()).collect();
            if let Some(pose) = pose {
                let to = &mut self.sketch.traced[to.i()];
                (to.body, to.pose) = (t.body.clone(), pose);
            }
        }
    }

    /// Every number of the part that is one of the document's, with which: all those the part
    /// may move, or a frame would leave the document's where it was.
    pub fn numbers(&self) -> &[(usize, usize)] {
        &self.params
    }

    /// A document entity as the part's, if it came along.
    pub fn entity_in(&self, doc: EntRef) -> Option<EntRef> {
        self.r.ent(doc)
    }

    /// A document point's index in the part, if it came along.
    pub fn point_in(&self, doc: usize) -> Option<usize> {
        self.r.point(doc)
    }

    /// A part point's index in the document.
    pub fn point_out(&self, part: usize) -> usize {
        self.to_doc[part]
    }

    /// A triangle of document points as part points — `None` if any did not come along.
    pub fn triangle_in(&self, t: (usize, usize, usize)) -> Option<(usize, usize, usize)> {
        Some((self.point_in(t.0)?, self.point_in(t.1)?, self.point_in(t.2)?))
    }

    /// The triangles of `ts` that came along, as part points.  One that did not is dropped: it
    /// names geometry this part cannot move, so there is no orientation here for it to guard.
    pub fn triangles_in(&self, ts: &[(usize, usize, usize)]) -> Vec<(usize, usize, usize)> {
        ts.iter().filter_map(|&t| self.triangle_in(t)).collect()
    }

    pub fn triangle_out(&self, t: (usize, usize, usize)) -> (usize, usize, usize) {
        (self.point_out(t.0), self.point_out(t.1), self.point_out(t.2))
    }

    /// Recorded root choices of the part, keyed as the document keys them.
    pub fn branches_out(&self, b: &BTreeMap<String, i32>) -> BTreeMap<String, i32> {
        b.iter()
            .map(|(k, &v)| match decompose::branch_key_points(k) {
                Some(p) => decompose::branch_record(
                    [self.point_out(p[0]), self.point_out(p[1]), self.point_out(p[2])],
                    v >= 0,
                ),
                None => (k.clone(), v),
            })
            .collect()
    }

    /// Copy the part's parameter values back into the document it came from.
    pub fn write_back(&self, sk: &mut Sketch) {
        for &(a, b) in &self.params {
            sk.params[b].value = self.sketch.params[a].value;
        }
        // this is a parameter write of its own — it does not go through `Sketch::set_x` — so the
        // dimensions written in terms of a free variable are brought up to date here too, or a
        // plan drag would leave the constraint list reading the number from before the gesture
        expr::sync_free(sk);
        // and a curve between an arc and another edge is weighed by where the arc now stands
        sk.weigh_beside();
    }
}
