//! What a sketch remembers and could work out again (`Caches`): every memo a reader keeps on the
//! drawing, in one place, with one way to forget it all.

use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};
use std::rc::Rc;

use crate::solid::Memo;

/// One evaluated solid remembered (`Caches::solid`): what it was built against and what it came
/// to, and the last place it was asked for since it moved, so a solid asked again where it now
/// stands is the one answer (its world box worked out once).
#[derive(Clone, Debug)]
pub struct SolidSlot {
    pub key: crate::solid::ShapeKey,
    pub built: Result<Rc<crate::solid::EvaluatedSolid>, String>,
    pub moved: Option<(crate::plane::Basis, Rc<crate::solid::EvaluatedSolid>)>,
    /// Whether it was found to be its field's (`solid::has_sweep`) when it was evaluated: one
    /// evaluation for every approximation, so a lookup finds it without asking that again (#1875).
    pub swept: bool,
}

/// A solid of a binding as its representative's result placed (#566, `Caches::placed`): the
/// result it was placed from, by identity, the motion it was placed by, and what that made.
#[derive(Clone, Debug)]
pub struct Placement<T> {
    pub(crate) of: Rc<T>,
    pub(crate) motion: crate::solid::Rigid,
    pub(crate) placed: Rc<T>,
}

impl<T> Placement<T> {
    /// What was placed, where it was placed from `of` by `motion`.
    pub(crate) fn hit(&self, of: &Rc<T>, motion: &crate::solid::Rigid) -> Option<Rc<T>> {
        (Rc::ptr_eq(&self.of, of) && self.motion == *motion).then(|| self.placed.clone())
    }
}

/// Forget solid `i`'s zoom history in a cache by solid and approximation once it holds eight:
/// its report and mesh entries are kept.
pub(crate) fn cap_zoom<V>(cache: &mut BTreeMap<(usize, (u8, u64)), V>, i: usize) {
    let zooms = (i, (2, 0))..=(i, (2, u64::MAX));
    if cache.range(zooms.clone()).count() >= 8 {
        let gone: Vec<_> = cache.range(zooms).map(|(k, _)| *k).collect();
        for k in gone {
            cache.remove(&k);
        }
    }
}

/// **What a reading of the drawing held still remembers** (#994): for as long as a reader holds
/// the sketch shared and has said so (`open`), nothing any key reads can change — every number,
/// entity and solid it walks is a plain field, written only through `&mut Sketch`, which that
/// borrow excludes — so the key of each solid (`MemoKey::at`) and each body's stratum
/// (`faces::cached`) is worked out once for the reading and handed back by identity to every
/// later asker, rather than walked again by each: a body rounded all over is asked both by every
/// region of every edge and corner, each walk as long as the body.  Forgotten when the outermost
/// reading ends, and never copied by a clone, which starts with nothing held and is held still by
/// none; the copy a reading makes to read a stratum (`faces::without`) is held for as long as it
/// lives, with what no body's terms are read by (`Held::beneath`).
#[derive(Debug, Default)]
pub struct Held {
    /// How many readings are open, one within another.
    depth: std::cell::Cell<usize>,
    /// Each solid's key, by solid and the bits of the unit it was read at.
    keys: RefCell<BTreeMap<(usize, u64), crate::solid::MemoKey>>,
    /// Each solid's key as a boundary (`MemoKey::boundary`), by solid.
    boundaries: RefCell<BTreeMap<usize, crate::solid::MemoKey>>,
    /// Each region's key as it is lowered (`MemoKey::lowered`), by solid.
    lowerings: RefCell<BTreeMap<usize, crate::solid::MemoKey>>,
    /// What each face family's boundary reads (`family::boundary_reads`), by solid.
    families: RefCell<BTreeMap<usize, Vec<f64>>>,
    /// What each solid is made of as its instance stands it (`Sketch::stand_alike`), by solid.
    stands: RefCell<BTreeMap<usize, Option<Rc<super::stands::Stands>>>>,
    /// Whether each solid can be built as far as it says itself (`solid::validate`, #534), by
    /// solid and the bits of the unit it was read at: the solids it is built on, or why not.
    #[allow(clippy::type_complexity)]
    sound: RefCell<BTreeMap<(usize, u64), Result<Rc<Vec<u32>>, String>>>,
    /// Each body's stratum (`faces::cached`), by body.
    strata: RefCell<BTreeMap<usize, Result<std::sync::Arc<crate::solid::faces::BodyFaces>,
                                            String>>>,
    /// The bodies whose strata are being read, the outermost first: shared with the copies those
    /// are read in (`beneath`), so one read to make itself is met however many copies down
    /// (`stratum_read`, #1904).
    reading: Rc<RefCell<Vec<usize>>>,
}

/// Body strata being read, until this is dropped (`Held::stratum_read`).
pub(crate) struct Reading(Rc<RefCell<Vec<usize>>>);

impl Drop for Reading {
    fn drop(&mut self) {
        self.0.borrow_mut().pop();
    }
}

impl Clone for Held {
    fn clone(&self) -> Held {
        Held::default()
    }
}

/// Ends a reading held still, however the reading ended: the outermost forgets what it held.
pub struct Holding<'a>(&'a Held);

impl Drop for Holding<'_> {
    fn drop(&mut self) {
        let depth = self.0.depth.get().saturating_sub(1);
        self.0.depth.set(depth);
        if depth == 0 {
            self.0.keys.borrow_mut().clear();
            self.0.boundaries.borrow_mut().clear();
            self.0.lowerings.borrow_mut().clear();
            self.0.families.borrow_mut().clear();
            self.0.sound.borrow_mut().clear();
            self.0.stands.borrow_mut().clear();
            self.0.strata.borrow_mut().clear();
        }
    }
}

impl Held {
    /// **Hold the drawing still** for as long as what is returned lives: what loops over the
    /// solids opens one (`let _holding = sk.caches.held.open();`), as does each evaluation, build,
    /// validation and refusal.  Readings nest; the outermost forgets what it held.
    pub fn open(&self) -> Holding<'_> {
        self.depth.set(self.depth.get() + 1);
        Holding(self)
    }

    /// **What a stratum's copy of the drawing holds** (`Caches::shared`): where the drawing is held
    /// still, the copy is too, made and read and dropped inside that reading; and it changes the
    /// bodies' terms alone, which no family's station reads, so what each family reads is the
    /// drawing's. Keyed again in every stratum, a drawing's one hull was written out whole for
    /// each of them, a second a time.
    fn beneath(&self) -> Held {
        let families = if self.holding() { self.families.clone() } else { Default::default() };
        Held { depth: std::cell::Cell::new(self.holding() as usize), families, reading: self.reading.clone(),
               ..Held::default() }
    }

    /// Whether a reading is open.
    fn holding(&self) -> bool {
        self.depth.get() > 0
    }

    /// What `held` holds for `k`, else `make`'s, held where a reading is open.  `make` may ask
    /// for more: nothing is borrowed while it runs.
    fn of<K: Ord, V: Clone>(&self, held: &RefCell<BTreeMap<K, V>>, k: K, make: impl FnOnce() -> V)
        -> V {
        if !self.holding() {
            return make();
        }
        if let Some(v) = held.borrow().get(&k) {
            return v.clone();
        }
        let v = make();
        held.borrow_mut().insert(k, v.clone());
        v
    }

    /// Solid `si`'s key at `unit`: the one held, else `walk`'s.
    pub(crate) fn key(&self, si: usize, unit: f64, walk: impl FnOnce() -> crate::solid::MemoKey)
        -> crate::solid::MemoKey {
        self.of(&self.keys, (si, unit.to_bits()), walk)
    }

    /// Solid `si`'s key as a boundary: the one held, else `walk`'s.
    pub(crate) fn boundary(&self, si: usize, walk: impl FnOnce() -> crate::solid::MemoKey)
        -> crate::solid::MemoKey {
        self.of(&self.boundaries, si, walk)
    }

    /// Region `si`'s key as it is lowered, over the stratum held: the one held, else `walk`'s.
    pub(crate) fn lowering(&self, si: usize, walk: impl FnOnce() -> crate::solid::MemoKey)
        -> crate::solid::MemoKey {
        self.of(&self.lowerings, si, walk)
    }

    /// What family `si`'s boundary reads: what is held, else `walk`'s.
    pub(crate) fn family(&self, si: usize, walk: impl FnOnce() -> Vec<f64>) -> Vec<f64> {
        self.of(&self.families, si, walk)
    }

    /// What solid `si` is made of as its instance stands it: what is held, else `walk`'s.
    pub(super) fn stands(&self, si: usize, walk: impl FnOnce() -> Option<Rc<super::stands::Stands>>)
        -> Option<Rc<super::stands::Stands>> {
        self.of(&self.stands, si, walk)
    }

    /// What solid `si`'s own soundness at `unit` came to: what is held, else `read`'s.
    pub(crate) fn sound(&self, si: usize, unit: f64, read: impl FnOnce() -> Result<Vec<u32>, String>)
        -> Result<Rc<Vec<u32>>, String> {
        self.of(&self.sound, (si, unit.to_bits()), || read().map(Rc::new))
    }

    /// Body `body`'s stratum: the one held, else `read`'s.
    pub(crate) fn stratum(&self, body: usize,
        read: impl FnOnce() -> Result<std::sync::Arc<crate::solid::faces::BodyFaces>, String>)
        -> Result<std::sync::Arc<crate::solid::faces::BodyFaces>, String> {
        self.of(&self.strata, body, read)
    }

    /// Body `body`'s stratum being read for as long as what is returned lives; `None` where it is
    /// being read already, so that it is read to make itself (#1904).
    pub(crate) fn stratum_read(&self, body: usize) -> Option<Reading> {
        if self.reading.borrow().contains(&body) {
            return None;
        }
        self.reading.borrow_mut().push(body);
        Some(Reading(self.reading.clone()))
    }
}

/// **The sketch's memos**: each result remembered against everything it was worked out from, so
/// a miss works out what a hit remembers and none of it is state — a drawing reads the same with
/// every one empty (`clear`). Interior, so `&Sketch` readers share them.
///
/// **What a clone keeps is deliberate**: a cloned sketch starts with every entry its original had,
/// each entry's value shared (an `Rc` or an `Arc`: the evaluated and exact solids, the meridians,
/// the lowerings, the bounded and canal builds, the bodies' faces) or copied by value (the
/// polylines, the rolls and the regions in general position), and the two then remember apart —
/// what the clone works out never reaches the original. A clone made to read the drawing changed
/// a little reads every operand it did not change from these: `Sketch::preview_body` joining
/// tools to a copy. The stratum a body's rounds read (`solid::faces::without`), which takes their
/// own terms out of a copy, shares the per-solid memos instead (`shared`, #994): what it builds
/// of the bodies beneath is the drawing's own, every other round's regions among it. A
/// clone made to solve (`views::place`'s part, `System::recharted`'s, a claim's sweep) copies
/// entries it never reads; cheap where nothing has been evaluated yet, as during elaboration.
/// Every key is what its entry read — numbers by value, a stratum by identity (`solid::MemoKey`)
/// — so an entry a clone keeps, or one a sharing copy or an earlier drawing of the same document
/// made (`carried`), is read only where its drawing still reads as it did.
///
/// Not here: the surfaces a host supplies for swept solids (`Sketch::field_surfaces`), which no
/// miss works out again, and where swept solids are meshed (`Sketch::field_meshing`), a setting.
#[derive(Clone, Debug, Default)]
pub struct Caches {
    /// **Whether these are an elaboration's** (#1980): what one remembers is read only where the
    /// drawing reads as it did to the last bit, and no build is moved to where a solid now
    /// stands.  A drawing elaborated carries what its passes built into the solve and the export,
    /// where one read back from an object file carries nothing, so an entry built a rounding away
    /// would make the two export two bodies.  Off once the elaboration ends (`settled`), its
    /// keys telling apart as they did: what a live drawing remembers of itself is read within
    /// the solve's step.
    pub to_the_bit: bool,
    /// Optional compiler session. The only entries carried across source edits.
    pub incremental: Option<Rc<crate::solid::Incremental>>,
    /// Each curve's polyline, remembered against everything it was computed from
    /// (`curve_polyline`).  A pick walks every drawn curve on every pointer move, and a traced
    /// curve's polyline is a march of `CURVE_STEPS` block solves — nine milliseconds a move on
    /// the gear, for a drawing that had not changed.
    pub polyline: RefCell<BTreeMap<usize, (Vec<f64>, Vec<(f64, f64)>)>>,
    /// Each solid's evaluated boundary, by solid and approximation, remembered against everything
    /// it was computed from (`solid::ShapeKey`).  `polyline`'s bargain, for the same reason: a
    /// repaint asks every derived view for its edges, and a boundary is a sweep of
    /// classifications over a drawing that has not changed.  Remembered by its *shape*, so a
    /// solid that has only moved rigidly since is the same evaluation under a new placement
    /// (#412): a part drawn in its own frame, scrubbed along a timeline, is built once.
    pub solid: RefCell<BTreeMap<(usize, (u8, u64)), SolidSlot>>,
    /// Each solid of a binding read as its representative's evaluation placed (#566), by solid and
    /// approximation: the representative's shape under its names, renamed once for every place
    /// it is moved to, and the last placement, which a repaint asks again.
    pub(crate) placed: RefCell<BTreeMap<(usize, (u8, u64)),
        (crate::solid::Renamed, Placement<crate::solid::EvaluatedSolid>)>>,
    /// The same for each such solid's exact B-rep, by solid.
    pub(crate) placed_exact: RefCell<BTreeMap<(usize, bool), Placement<crate::solid::Exact>>>,
    /// Each static solid's exact B-rep (`solid::Exact`), remembered against `solid::reads` alone:
    /// it does not depend on an approximation, so it is built once for a geometry and only meshed
    /// again for each one the evaluated solids above ask for.
    pub exact: Memo<Result<Rc<crate::solid::Exact>, String>>,
    /// Each swept body another of its binding places (`Sketch::bound_where`), built exactly by
    /// this kernel (`brep::export::exact`) to the tolerance it was asked at, against
    /// `solid::reads`: a closed instance's gear, shaped once and placed for every copy.
    pub(crate) swept_exact: Memo<(Option<u64>, Rc<crate::brep::export::Exact>)>,
    /// Whether each solid's boundary is the field's (`solid::has_sweep`), against `solid::reads`:
    /// asked before every evaluation, a remembered one too, and it reads every operand's route.
    pub(crate) swept: Memo<bool>,
    /// Each solid's exact B-rep as it was built or supplied, by the shape it was of and where that
    /// stood (#1371): moved where the solid has only moved since (`Sketch::own_exact`), so a
    /// touching pair asked at every sample of a sweep builds neither again.
    pub(crate) exact_moved: crate::solid::Rigidly<Rc<crate::solid::Exact>>,
    /// `swept`, likewise: a rigid move makes no sweep of a solid.
    pub(crate) swept_moved: crate::solid::Rigidly<bool>,
    /// Each region solid's meridian (`solid::region::meridian`), against `solid::reads`: every
    /// evaluator, the validation and admission read it, and it is a fold of exact Booleans.
    pub meridian:
        Memo<Result<Rc<crate::solid::region::Meridian>, crate::solid::region::Refusal>>,
    /// Each region solid's reading in general position (`solid::region::in_general_position`),
    /// against its own terms and the strata it reads: validation, the sweep test and the field
    /// each ask it.
    pub(crate) general: Memo<Option<Result<crate::solid::RegionField, String>>>,
    /// Each region solid's lowering (`solid::lowering::lowered`, #194), against its own terms and
    /// the stratum it reads: the recipe and the exact boundary each ask it, and its gate reads the
    /// field.
    pub(crate) lowering: Memo<Result<Rc<Vec<crate::solid::lowering::Piece>>, crate::solid::lowering::Refusal>>,
    /// The latest constructions a lowering's gate built and meshed (`solid::lowering::gated`),
    /// each against the recipe node it was built from (and the stratum a rolled one rolls
    /// against, by identity): the regions a round makes for each order of the faces it names,
    /// where it does not state each once (#415, `lowering::GATED`), lower to one construction.
    /// A few, oldest asked forgotten
    /// first: a mesh fine enough to gate by is large.
    pub(crate) gated: RefCell<Vec<Rc<crate::solid::lowering::Gated>>>,
    /// The pieces last read off a body for a region, each against the region's own terms and that
    /// body (`solid::lowering::pieces_of`), as many as are gated together: read for a batch of
    /// regions on every core (`lowering::ahead`), then asked by each region's own lowering.
    pub(crate) pieces: RefCell<Vec<crate::solid::lowering::ReadOff>>,
    /// Each region solid in general position built as the common of its terms
    /// (`solid::bounded::built`, #238), against `solid::reads`: the sweep test, the recipe and
    /// the exact boundary each ask it, and its gate reads the field.
    pub(crate) bounded: Memo<Option<Result<Rc<crate::solid::bounded::Bounded>, String>>>,
    /// Each region solid that is a face carried over an interval of a constant twist built as
    /// the kernel's carried profile (`solid::carried::built`, #846), against `solid::reads`: the
    /// sweep test and the recipe each ask it, and its gate reads the field.
    pub(crate) carried: Memo<Option<Result<Rc<crate::solid::carried::Carried>, String>>>,
    /// Each region solid within reach of a body built as the body grown by the kernel's offset
    /// (`solid::grown::built`), against `solid::reads`: the sweep test, the recipe and the exact
    /// boundary each ask it, and its gate reads the field.
    pub(crate) grown: Memo<Option<Result<Rc<crate::solid::grown::Grown>, String>>>,
    /// Each shell's cavity built as the body hollowed by the kernel's offset (`solid::shelled::built`), against
    /// its sets' numbers and the stratum of the body it hollows: the sweep test and the recipe each
    /// ask it, and its gate reads the body's field.
    pub(crate) shelled: Memo<Option<Result<Rc<crate::solid::shelled::Shelled>, String>>>,
    /// Each body's rounds taken off (`solid::unrounded::taken_off`, #993), by the body, against its
    /// stratum and every term that says so: each of those terms and the recipe ask it.
    pub(crate) unrounded: Memo<Result<Rc<crate::solid::unrounded::Unrounded>, String>>,
    /// Each ball's sweep built as its tube or refused by its rows (`solid::canal::built`, #238, #684
    /// D), against `solid::reads`: the sweep test, the recipe, the exact boundary and admission each
    /// ask it, and its gate reads the field.
    pub(crate) canal: Memo<Option<Result<Rc<crate::solid::canal::Canal>, crate::solid::canal::Why>>>,
    /// Each swept tool built into the B-rep the kernel reads it by (`solid::cad::tool_brep`, #721
    /// F1c), by the tool, against what it reads: the canal, the planar subtraction class and
    /// admission each ask it.
    pub(crate) tool: Memo<Result<std::sync::Arc<crate::brep::topo::Brep>, String>>,
    /// Each mirrored instance's solid as what stands outside the instance reads it
    /// (`solid::cad::image`, #1835), against what it reads and the reflection.
    pub(crate) image: Memo<Result<std::sync::Arc<crate::brep::topo::Brep>, String>>,
    /// Each sweep's roll through a body (`solid::roll::interval`, #271), against `solid::reads`:
    /// admission, the field and the exact construction each ask it.
    pub(crate) roll: Memo<Result<[f64; 2], String>>,
    /// Each sweep under a driven joint read as its joint's over the law's reach
    /// (`solid::paced::restated`, #684 L), against `solid::reads`, a law left unread remembered
    /// too: every entry point asks it.
    pub(crate) paced: Memo<Option<(u32, [f64; 2])>>,
    /// Each sweep of a union within an intersection or a cut read by the union's members or whole
    /// (`solid::distributed`, #699 A), against what the body cutting it reads: every entry point
    /// asks it, and it is up to two admissions.
    pub(crate) parts: Memo<bool>,
    /// Each body's faces as regions read them (`solid::faces::BodyFaces`, #183), against
    /// `solid::reads`: every round over one body reads the same stratum.
    pub faces: Memo<Result<std::sync::Arc<crate::solid::faces::BodyFaces>, String>>,
    /// Each body's faces as the drawing finishes it, its rounds made (`BodyFaces::whole`, #510
    /// P7), against `solid::reads`: every scenario and report over one body reads the same build.
    pub whole: Memo<Result<std::sync::Arc<crate::solid::faces::BodyFaces>, String>>,
    /// Each body built exactly that another's field reads by its own boundary
    /// (`solid::field::BuiltField`, #419), against `solid::reads`: none where it is not read so.
    pub(crate) built: Memo<Option<crate::solid::BuiltField>>,
    /// Each face family stepped (`solid::family::built`, #243 L1), against `solid::reads` at the
    /// unit it was stepped at: validation and the evaluation each ask it, and it is a solve a
    /// station.
    pub(crate) family: Memo<Result<Rc<crate::solid::family::Family>, String>>,
    /// Each face family stepped and its walls, against what the stepping reads
    /// (`solid::family::stepping`): its stations' parts, not every number of the drawing — so a
    /// family the drawing moved elsewhere around, as the elaboration's next pass draws it, is
    /// not stepped again.
    pub stepping: crate::solid::Steppings,
    /// Each developable panel's band faceted (`solid::sheet::band`, #645), against `solid::reads`
    /// at the unit it was faceted at.
    pub(crate) sheet: Memo<Result<Rc<crate::solid::sheet::Band>, String>>,
    /// Each closed shell read (`solid::enclosed::built`, #953), against `solid::reads` at the unit
    /// its panels were drawn at.
    pub(crate) shell: Memo<Result<Rc<crate::solid::enclosed::Shell>, String>>,
    /// Each declared parameter's march (`follow::followed`, #391 S4), by its name, against every
    /// number of the drawing: a trace over it and the report each read it, and it is a solve a
    /// station.
    #[allow(clippy::type_complexity)]
    pub(crate) followed: RefCell<BTreeMap<String, (Vec<f64>, Rc<Result<crate::follow::Followed,
                                                                       String>>)>>,
    /// Each point in space traced over a parameter, in space (`Sketch::followed_world`, #398 F),
    /// by curve, against the march's key and its stretch: the scene in space draws it every time
    /// it is built, and it is a solve an instant.
    #[allow(clippy::type_complexity)]
    pub(crate) traced3: RefCell<BTreeMap<usize, (Rc<Result<crate::follow::Followed, String>>,
                                                  [f64; 2], Vec<[f64; 3]>)>>,
    /// Each set traced from a point on it (`set_trace::traced`, #106), by its use, against what
    /// the trace reads: the scene draws it every time it is built.
    #[allow(clippy::type_complexity)]
    pub(crate) set_traces: RefCell<BTreeMap<usize, (Vec<f64>, Rc<Result<crate::set_trace::Piece,
                                                                         crate::set_trace::Why>>)>>,
    /// Each set meshed from a point on it (`set_trace::meshed`), as `set_traces` holds a curve.
    #[allow(clippy::type_complexity)]
    pub(crate) set_sheets: RefCell<BTreeMap<usize, (Vec<f64>, Rc<Result<crate::set_trace::Sheet,
                                                                         crate::set_trace::Why>>)>>,
    /// Each profile generated under frames the drawing moves, its encoding with their tables
    /// attached (`Sketch::generated_flat`, #398 F), by curve, against the rides it read and its
    /// plane: a curve's every point reads it.
    #[allow(clippy::type_complexity)]
    pub(crate) generated: RefCell<BTreeMap<usize, (Vec<crate::motion::Ride>, [f64; 9],
                                                    Rc<Vec<f64>>)>>,
    /// Each frame the drawing moves read as a motion (`motion::Track`, #398 F), by its parameter
    /// and its frame, against the march it was read off (by identity): a sweep and its bounds
    /// read it at every query, and it is a solve at every node it adds between the stations.
    #[allow(clippy::type_complexity)]
    pub(crate) tracks: RefCell<BTreeMap<(String, u32), (Rc<Result<crate::follow::Followed,
        String>>, std::sync::Arc<crate::motion::Track>)>>,
    /// The largest side of the box round the objects shown (`overview::panes`, #679), against
    /// every number of the drawing, its shape epoch and how many surfaces a host supplied, and
    /// which objects are shown: a pick asks it of every pane and axis on every pointer move,
    /// and it is a walk of every object's reads.
    #[allow(clippy::type_complexity)]
    pub objects_side: RefCell<Option<(Vec<f64>, [usize; 2], Vec<usize>, Option<f64>)>>,
    /// Each point's hidden point (`Sketch::lift_of`).
    pub(crate) lifted: RefCell<Lifted>,
    /// Which rows each owner's are, and the axes a row places (`Owned`).
    pub(crate) owned: RefCell<Owned>,
    /// Which frames stand at each place (`Standing::before`).
    pub(crate) standing: RefCell<Standing>,
    /// What a reading held still remembers (`Held::open`, #994): never copied by a clone, and
    /// not cleared by `clear`, which a reading may call while it is open; it forgets when the
    /// reading ends.
    pub held: Held,
}

/// **Which hidden point lifts each point** (#1986), by point: every row in space asks it of every
/// point it reads, and looked for among `Sketch::lifts` each asking was as long as the drawing.
/// The lifts only ever grow (`Sketch::lift_point`), so what was read of them stands, and those
/// minted since are read as it is asked; of a drawing holding fewer it is read again.
#[derive(Clone, Debug, Default)]
pub(crate) struct Lifted {
    /// How many of the lifts are read.
    read: usize,
    at: Vec<u32>,
}

impl Lifted {
    const NONE: u32 = u32::MAX;

    pub(crate) fn of(&mut self, lifts: &[super::LiftE], p: usize) -> Option<usize> {
        if lifts.len() < self.read {
            *self = Lifted::default();
        }
        for (k, l) in lifts.iter().enumerate().skip(self.read) {
            let p = l.point as usize;
            if self.at.len() <= p {
                self.at.resize(p + 1, Self::NONE);
            }
            if self.at[p] == Self::NONE {
                self.at[p] = k as u32;
            }
        }
        self.read = lifts.len();
        self.at.get(p).filter(|&&k| k != Self::NONE).map(|&k| k as usize)
    }
}

/// **Which rows each owner's are** (#1986, `Sketch::derive`), by where they stand in the list: each
/// plane and axis made derives its own, and looked for among all the rows each deriving was as long
/// as the drawing.  **And which axes a row places** (`Constraint::axes_placed_by`), which every plane
/// stood on an axis asks.  Rows are added at the end, each under an id of its own, and whose a row is
/// never changes; so while the last row read still stands where it did, what was read of those before
/// it stands, and those added since are read as it is asked.  One taken out moves it, and the rows
/// are read again, as they are once one is restated (`Sketch::restate`) or they are put in another
/// order (`Sketch::order_rows`, and never on the field: an exchange before the last goes unseen).
#[derive(Clone, Debug, Default)]
pub(crate) struct Owned {
    /// How many of the rows are read, and the id of the last.
    read: usize,
    last: u32,
    of: BTreeMap<super::Owner, Vec<usize>>,
    /// The axes a row places.
    placed: BTreeSet<usize>,
}

impl Owned {
    pub(crate) fn of(&mut self, rows: &[crate::constraints::Constraint], owner: super::Owner)
        -> Vec<usize> {
        self.read(rows);
        self.of.get(&owner).cloned().unwrap_or_default()
    }

    /// Whether a row places axis `r`.
    pub(crate) fn places(&mut self, rows: &[crate::constraints::Constraint], r: usize) -> bool {
        self.read(rows);
        self.placed.contains(&r)
    }

    fn read(&mut self, rows: &[crate::constraints::Constraint]) {
        let stands = self.read == 0
            || rows.get(self.read - 1).is_some_and(|c| c.id == self.last);
        if !stands {
            *self = Owned::default();
        }
        for (i, c) in rows.iter().enumerate().skip(self.read) {
            if let super::Origin::Intrinsic(o) = c.origin {
                self.of.entry(o).or_default().push(i);
            }
            self.placed.extend(c.axes_placed_by());
        }
        self.read = rows.len();
        self.last = rows.last().map_or(0, |c| c.id);
    }
}

/// **Which frames stand at each place** (#1986), by the place's numbers: a plane standing at
/// another's asks which were built there before it (`Sketch::rows_of`).  Frames are only ever added,
/// each at the place it is made with; one read before its chart was is looked at each time.
#[derive(Clone, Debug, Default)]
pub(crate) struct Standing {
    /// How many of the frames are read.
    read: usize,
    at: BTreeMap<[u32; 3], Vec<usize>>,
    bare: Vec<usize>,
}

impl Standing {
    /// The frames before `f` that may stand at `o`, in order.
    pub(crate) fn before(&mut self, frames: &[super::FrameE], f: usize, o: [u32; 3]) -> Vec<usize> {
        if frames.len() < self.read {
            *self = Standing::default();
        }
        for (i, g) in frames.iter().enumerate().skip(self.read) {
            match &g.chart {
                Some(c) => self.at.entry(c.o).or_default().push(i),
                None => self.bare.push(i),
            }
        }
        self.read = frames.len();
        let there = self.at.get(&o).into_iter().flatten();
        let mut found: Vec<usize> = there.chain(&self.bare).copied().filter(|&i| i < f).collect();
        found.sort_unstable();
        found
    }
}

/// One evaluation the memos hold: a solid's own (`Caches::solid`) or a binding's placed
/// (`Caches::placed`), by its solid and approximation.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum Evaluation {
    Own((usize, (u8, u64))),
    Placed((usize, (u8, u64))),
}

impl Evaluation {
    /// The solid it is of.
    pub(crate) fn solid(self) -> usize {
        match self { Evaluation::Own((i, _)) | Evaluation::Placed((i, _)) => i }
    }
}

impl Caches {
    /// Every evaluation held.
    pub(crate) fn evaluations(&self) -> BTreeSet<Evaluation> {
        self.solid.borrow().keys().map(|&k| Evaluation::Own(k))
            .chain(self.placed.borrow().keys().map(|&k| Evaluation::Placed(k))).collect()
    }

    /// How many facets evaluation `e` holds; none where it is not held, or was refused.
    pub(crate) fn facets(&self, e: Evaluation) -> usize {
        match e {
            Evaluation::Own(k) => self.solid.borrow().get(&k)
                .and_then(|s| s.built.as_ref().ok()).map_or(0, |s| s.facet_count()),
            Evaluation::Placed(k) => self.placed.borrow().get(&k).map_or(0, |(_, p)| p.placed.facet_count()),
        }
    }

    /// **How many facets the evaluations held come to**: what a reader that lets them go is held to
    /// by (#1888) — a count, and so the same on any machine.
    pub fn facets_held(&self) -> usize {
        self.evaluations().into_iter().map(|e| self.facets(e)).sum()
    }

    /// Let evaluation `e` go: asked again, it is made again.
    pub(crate) fn let_go(&self, e: Evaluation) {
        match e {
            Evaluation::Own(k) => { self.solid.borrow_mut().remove(&k); }
            Evaluation::Placed(k) => { self.placed.borrow_mut().remove(&k); }
        }
    }

    /// **What a drawing of the same document made again starts from** (#994): every solid's
    /// memo, each entry still keyed by everything it read, so the next drawing reads one only
    /// where its own solid reads as this one's did — an elaboration's next pass, which draws the
    /// whole document again to run a block over the faces this one built, builds none of the
    /// bodies it builds alike again.  The rest (polylines, marches, the objects' box) is left
    /// behind: they are keyed by curve or by name, and a drawing made again reads them afresh.
    /// Taken, not copied: the drawing it is taken from is done with.
    pub fn carried(self) -> Caches {
        Caches {
            polyline: Default::default(),
            followed: Default::default(),
            tracks: Default::default(),
            traced3: Default::default(),
            set_traces: Default::default(),
            set_sheets: Default::default(),
            generated: Default::default(),
            objects_side: Default::default(),
            lifted: Default::default(),
            owned: Default::default(),
            standing: Default::default(),
            held: Held::default(),
            // what these remember is asked by key alone, so no solid that takes another's index in
            // the next pass takes what was built for it
            exact: self.exact.carried(),
            exact_moved: Default::default(),
            swept_moved: Default::default(),
            faces: self.faces.carried(),
            stepping: self.stepping.carried(),
            lowering: self.lowering.carried(),
            ..self
        }
    }

    /// These, once an elaboration ends: of what only its passes before the last remembered, the
    /// latest of each of the `solids` it ended with (`Memo::settled`).
    pub fn settled(self, solids: &[super::SolidE]) -> Caches {
        Caches {
            exact: self.exact.settled(solids), faces: self.faces.settled(solids),
            lowering: self.lowering.settled(solids),
            to_the_bit: false,
            stepping: self.stepping.settled(),
            // (keyed by shape, and read moved: a drawing read back has none of these)
            solid: Default::default(), placed: Default::default(), exact_moved: Default::default(),
            ..self
        }
    }

    /// **What a copy of the drawing changed only in what some solids read remembers into**
    /// (#994): every solid's memo this one's own (`Memo::shared`), the rest copied as a clone
    /// copies them.  An entry is keyed by everything its solid reads, so the copy reads one this
    /// drawing made only where its solid reads as it does here, and this drawing one the copy made
    /// likewise: the stratum a body's rounds read (`faces::without`, the body with its rounds
    /// taken out) builds the bodies beneath it — every other round, each lowered and gated —
    /// for the drawing itself, not for a copy dropped once the stratum is read.
    pub fn shared(&self) -> Caches {
        Caches {
            to_the_bit: self.to_the_bit,
            incremental: self.incremental.clone(),
            polyline: self.polyline.clone(),
            solid: self.solid.clone(),
            placed: self.placed.clone(),
            placed_exact: self.placed_exact.clone(),
            exact: self.exact.shared(),
            swept_exact: self.swept_exact.shared(),
            swept: self.swept.shared(),
            exact_moved: self.exact_moved.clone(),
            swept_moved: self.swept_moved.clone(),
            meridian: self.meridian.shared(),
            general: self.general.shared(),
            lowering: self.lowering.shared(),
            gated: self.gated.clone(),
            pieces: self.pieces.clone(),
            bounded: self.bounded.shared(),
            carried: self.carried.shared(),
            grown: self.grown.shared(),
            shelled: self.shelled.shared(),
            unrounded: self.unrounded.shared(),
            canal: self.canal.shared(),
            tool: self.tool.shared(),
            image: self.image.shared(),
            roll: self.roll.shared(),
            paced: self.paced.shared(),
            parts: self.parts.shared(),
            faces: self.faces.shared(),
            whole: self.whole.shared(),
            built: self.built.shared(),
            family: self.family.shared(),
            stepping: self.stepping.shared(),
            sheet: self.sheet.shared(),
            shell: self.shell.shared(),
            followed: self.followed.clone(),
            traced3: self.traced3.clone(),
            set_traces: self.set_traces.clone(),
            set_sheets: self.set_sheets.clone(),
            generated: self.generated.clone(),
            tracks: self.tracks.clone(),
            objects_side: self.objects_side.clone(),
            lifted: self.lifted.clone(),
            owned: self.owned.clone(),
            standing: self.standing.clone(),
            held: self.held.beneath(),
        }
    }

    /// Forget everything remembered: the next reader of each works it out again.
    pub fn clear(&self) {
        self.polyline.borrow_mut().clear();
        self.solid.borrow_mut().clear();
        self.exact.clear();
        self.placed.borrow_mut().clear();
        self.placed_exact.borrow_mut().clear();
        self.swept.clear();
        self.exact_moved.clear();
        self.swept_moved.clear();
        self.swept_exact.clear();
        self.meridian.clear();
        self.general.clear();
        self.lowering.clear();
        self.gated.borrow_mut().clear();
        self.pieces.borrow_mut().clear();
        self.bounded.clear();
        self.carried.clear();
        self.grown.clear();
        self.shelled.clear();
        self.unrounded.clear();
        self.canal.clear();
        self.tool.clear();
        self.image.clear();
        self.roll.clear();
        self.paced.clear();
        self.faces.clear();
        self.whole.clear();
        self.built.clear();
        self.family.clear();
        self.stepping.clear();
        self.sheet.clear();
        self.shell.clear();
        self.followed.borrow_mut().clear();
        self.tracks.borrow_mut().clear();
        self.traced3.borrow_mut().clear();
        self.set_traces.borrow_mut().clear();
        self.set_sheets.borrow_mut().clear();
        self.generated.borrow_mut().clear();
        self.objects_side.borrow_mut().take();
    }
}
