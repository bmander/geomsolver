//! **A face family** (#243 L1): the solid a face of a station sweeps as the station's running
//! number runs over a declared parameter, `sweep(I(…).f over s)` — §6.5's curve one dimension
//! up — or a face of the drawing itself as the parameter runs, `sweep(sec over s)` (#398 B), its
//! station the drawing, drawn where the parameter stands.  A face drawn in a frame along a path
//! (#398 C) stands at each station where the frame's motion puts it (`Along`).
//!
//! The station is drawn once, hidden, at the middle of the interval (`flatten::Held`), and solved
//! there with the drawing.  Here it is solved again at every other station: the part of the
//! drawing it is (`graft::Part`, everything else held where the drawing stands), its running number
//! moved (`Sketch::held`), its expressions worked out again (`expr::evaluate`) and its unknowns
//! solved, **each station warm-started from its neighbour**, so the branch the drawing chose is
//! the one carried — a step whose stations disagree with the chord between them more than the
//! sheet's flatness is halved, which is also what catches a jump to another branch.
//!
//! A station inside the interval must be **regular**: solved, and of full column rank (no degree
//! of freedom, no lost equation).  Only an end may lose rank — a section shrunk to its apex, an
//! edge to a point — and an end that does is **read as its limit** (`s → b⁻`, finding 9), never
//! solved: the stations close in on it, and the samples are carried to it quadratically.
//!
//! **Correspondence is identity**: each loop is the same edges, entered by the same ends, at every
//! station, so the edge `ab` here is `ab` there, and each edge is sampled at the same fractions of
//! its own run everywhere.  The topology is the station's and is fixed: an interior station whose
//! section crosses itself, loses an edge, turns an edge over or lets a hole touch is refused there,
//! and so is one whose section reaches past the others' (the swept volume crossing itself, which a
//! bend does where the section reaches its centre of curvature).
//!
//! What the stations sweep is faceted: neighbouring stations' samples joined by quads, the two
//! ends capped.  The caps are `start` and `end`; a wall is named by the path of the section's
//! edge under its instance (`sec.outer.ab`, finding 12), so a name never depends on position.

#[allow(unused_imports)]
use crate::fmath::Det;
use super::*;
use crate::graft::Part;
use crate::model::Leg;
use crate::space::sub;
use crate::vocab::num;
use plane::{cross, dot, norm};
use crate::brep::family::Run;
use crate::brep::recipe::{Family as Walls, FamilyWall};
use std::collections::BTreeSet;
use std::rc::Rc;

type V = [f64; 3];


/// The most stations a family is cut into: past it a step is taken as it stands.
const MAX_STATIONS: usize = 4096;

/// How finely the interval is stepped at most, and at least, as fractions of it: the first step
/// and the coarsest, so a straight family still has stations enough to judge, and the finest a
/// step is halved to before a station that will not solve is refused there.
const FIRST_STEP: f64 = 1.0 / 64.0;
const COARSEST: f64 = 1.0 / 16.0;
const FINEST: f64 = 1e-6;

/// The most samples times stations a family is faceted into, the loft's budget: past it the
/// stations filled in between the solved ones are cut in proportion.
const FACETED: usize = 8192;

/// How near an end the stations close in before it is read as their limit, as a fraction of the
/// interval: the limit's error goes as its cube.
const LIMIT_GAP: f64 = 1e-4;

/// How far a sample of a station may be off its neighbour's plane, of the section's size, and be on
/// the line the one turns into the other about: what the stations' solves leave.
const HINGED: f64 = 1e-9;

/// One edge of a loop as the family walks it: the edge, the end it is entered by, and its wall.
#[derive(Clone, Copy, Debug)]
struct Walked {
    edge: EntRef,
    from: u32,
    wall: usize,
}

/// One station: where it stands on the interval, the plane its section is drawn in, its loops
/// sampled — on the plane's page and in space — and the part's parameters there, so it can be
/// read again (empty where no solve stood at it: an end read as a limit, a station filled in).
#[derive(Clone, Debug)]
struct Station {
    s: f64,
    basis: Basis,
    page: Vec<Vec<(f64, f64)>>,
    world: Vec<Vec<V>>,
    x: Vec<f64>,
}

/// **A face family, stepped**: its stations in order of the running number, each loop's samples
/// joined to the next station's, and what each step of a loop is a piece of.
#[derive(Debug)]
pub(crate) struct Family {
    stations: Vec<Station>,
    /// Per loop, per sample: the wall the step from it to the next sample belongs to (an index
    /// into `names`), and whether that step is a chord of a curved edge.
    steps: Vec<Vec<(usize, bool)>>,
    /// The walls' names, by the paths of the section's edges under its instance.
    names: Vec<String>,
    /// Per loop, whether it runs clockwise on its plane's page at the drawn station.
    cw: Vec<bool>,
    /// Whether the section's normal points the way the family runs.
    forward: bool,
    /// The sheet's flatness the family was stepped at.
    tol: f64,
    /// The flow each leg's station was integrated by, where it states a rate (#339 D3; one a
    /// link of a chain, #363 S4), for its walls.
    flows: Vec<super::rated::Shared>,
}

/// The family solid `si` stepped at `unit`, remembered against everything it reads
/// (`Caches::family`) and, where the drawing moved elsewhere, against what its stepping reads
/// (`stepping`).  Stepped no coarser than a report asks, so validation, a report and a mesh, each
/// asking at its own unit, share one stepping.
pub(crate) fn built(sk: &Sketch, si: usize, unit: f64) -> Result<Rc<Family>, String> {
    let unit = unit.min(REPORT_UNIT);
    sk.caches.family.get_or(si, MemoKey::at(sk, si, unit),
                            || stepping(sk, si, unit)?.family.clone())
}

/// **A family stepped, and its walls** (`march`, `walls`), as `Steppings` remembers them.
#[derive(Debug)]
pub struct Stepping {
    family: Result<Rc<Family>, String>,
    /// Its walls as `walls` reads them over the stepping, but for the carry its statements say
    /// (`stated_carry`, read of the drawing outside the station's part): asked of the stepping at
    /// `REPORT_UNIT` alone.
    walls: std::cell::OnceCell<Result<Rc<Walls>, String>>,
    /// Where its station stands solved at home, and everything else its stepping reads (`home_of`).
    home: Option<Home>,
    /// A number of its own, by which what is built of it is remembered (`boundary_reads`).
    id: u64,
    /// The digest of what its stepping reads (`stepping_key`), by which a store keeps it and its
    /// walls for another run (`Incremental::kept`).
    reads: u64,
}

/// Where a family's station stands solved at home (`home_of`).
#[derive(Debug)]
struct Home {
    /// What its stepping reads, but where the station starts and which way its triangles turn.
    reads: String,
    /// The station's own unknowns there.
    x: Vec<f64>,
    /// The root choices its part of the drawing states (`Sketch::orientations`, and those recorded
    /// beside them, `branches`).
    turns: std::collections::BTreeMap<String, i32>,
    /// Where the station started.
    from: SteppedFrom,
}

/// **Where a family's march was begun** (`Sketch::stepped_from`, #1980): all its part of the drawing
/// says that `Home::reads` leaves out, so that the part put there again is the one stepped.
#[derive(Clone, Debug)]
pub struct SteppedFrom {
    /// The digest of `Home::reads`, by which a family that may be stepped from here is told.
    home: u64,
    /// The digest of what the stepping read, from here (`Stepping::reads`).
    reads: u64,
    /// The part's parameters, and what each is scaled by.
    x: Vec<f64>,
    scales: Vec<f64>,
    /// The ways its triangles were stated to turn, and the branches recorded.
    orientations: std::collections::BTreeMap<String, i32>,
    branches: std::collections::BTreeMap<String, i32>,
}

crate::record!(SteppedFrom { home, reads, x, scales, orientations, branches });

impl SteppedFrom {
    /// Put a part of the drawing where this one started.
    fn start(&self, part: &mut Sketch) {
        put(part, &self.x);
        for (p, &scale) in part.params.iter_mut().zip(&self.scales) {
            p.scale = scale;
        }
        part.orientations = self.orientations.clone();
        part.branches = self.branches.clone();
    }
}

impl Stepping {
    /// Whether this is the stepping of a drawing whose station stands at `now`, `part` its part:
    /// alike in all it reads, standing where this one stood, and every way either says a triangle
    /// turns kept at each station of this one's — the solves of a march hold the drawing to those
    /// (`solve::orientations_hold`), so one that keeps them all unasked is the one they make.  An
    /// elaboration states them as its last pass ends, after the passes that name faces.
    fn stands(&self, now: &Home, part: &Sketch) -> bool {
        let Some(was) = &self.home else { return false };
        if was.reads != now.reads || was.x.len() != now.x.len()
            || !was.x.iter().zip(&now.x).all(|(a, b)| (a - b).abs() <= HOME * (1.0 + a.abs())) {
            return false;
        }
        if was.turns == now.turns { return true }
        if was.turns.iter().any(|(k, v)| now.turns.get(k).is_some_and(|w| w != v)) { return false }
        let Ok(family) = &self.family else { return false };
        let mut at = part.clone();
        at.orientations = was.turns.iter().chain(&now.turns).map(|(k, v)| (k.clone(), *v)).collect();
        // (a station filled in, or read as a limit, is none a solve stood at)
        family.stations.iter().filter(|st| !st.x.is_empty()).all(|st| {
            put(&mut at, &st.x);
            st.x.len() == at.params.len() && crate::solve::orientations_hold(&at)
        })
    }
}

crate::record!(Station { s, basis, page, world, x });

/// A family stepped, as a store keeps it: one that integrates a rate has none, its flows shared
/// with the walls run after it.
impl crate::archive::Wire for Family {
    fn put(&self, out: &mut Vec<u8>) -> Option<()> {
        if self.flows.iter().any(|f| f.0.is_some()) { return None }
        self.stations.put(out)?;
        self.steps.put(out)?;
        self.names.put(out)?;
        self.cw.put(out)?;
        self.forward.put(out)?;
        (self.tol, self.flows.len()).put(out)
    }
    fn get(r: &mut crate::archive::Reader<'_>) -> Option<Self> {
        let (stations, steps, names, cw, forward) = r.read()?;
        let (tol, flows) = r.read::<(f64, usize)>()?;
        Some(Family { stations, steps, names, cw, forward, tol, flows: vec![Default::default(); flows] })
    }
    crate::whole!();
}

fn next_id() -> u64 {
    static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
    NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

/// **Where an end of family `si` lies** (#162): the plane its section stands in there, and the
/// middle of the section's outline.
pub(super) fn cap(sk: &Sketch, si: usize, end: bool) -> Result<(Basis, V), String> {
    let f = built(sk, si, REPORT_UNIT)?;
    let at = if end { f.stations.last() } else { f.stations.first() };
    let at = at.ok_or("it has no stations")?;
    let ring = at.page.first().ok_or("its section is no face")?;
    let (x, y) = super::ring_centroid(ring);
    Ok((at.basis, at.basis.lift(x, y)))
}

/// **The plane touching the wall `face` of family `si`** (#1576) at the point of it nearest `near`,
/// or at its middle: facing out of the material, `v` the way the family runs.  Read off the wall's
/// facets, so it is where a solve starts and not where the wall is.
pub(super) fn touching(sk: &Sketch, si: usize, face: &str, near: Option<V>) -> Result<Basis, String> {
    let f = built(sk, si, REPORT_UNIT)?;
    let wall = f.names.iter().position(|n| n == face).ok_or("the section has no such edge")?;
    let near = near.or_else(|| {
        let st = &f.stations[f.stations.len() / 2];
        f.steps.iter().zip(&st.world).find_map(|(steps, world)| {
            let on: Vec<usize> = (0..steps.len()).filter(|&i| steps[i].0 == wall).collect();
            let i = *on.get(on.len() / 2)?;
            // a straight edge is one step, whose middle is the wall's
            let (a, b) = (world[i], world[(i + 1) % world.len()]);
            Some(std::array::from_fn(|q| (a[q] + b[q]) / 2.0))
        })
    }).ok_or("the section has no such edge")?;
    let prim = f.primitive([0.0; 3], "");
    let mut best: Option<(f64, V, V)> = None;
    for facet in prim.facets.iter().filter(|x| x.face == wall + 2) {
        for w in facet.pts[1..].windows(2) {
            let (p, _) = crate::space::closest_on_triangle(near, facet.pts[0], w[0], w[1]);
            let d = norm(sub(p, near));
            if best.is_none_or(|b| d < b.0) {
                best = Some((d, p, facet.n));
            }
        }
    }
    let (_, o, n) = best.ok_or("it has no extent to touch")?;
    let along = f.stations.iter().min_by(|a, b| {
        let off = |st: &Station| dot(sub(o, st.basis.o), st.basis.normal()).abs();
        off(a).total_cmp(&off(b))
    }).map_or(n, |st| st.basis.normal());
    let along = if f.forward { along } else { crate::space::scale(along, -1.0) };
    let across = plane::unit(cross(along, n)).ok_or("it lies along its own section there")?;
    Ok(Basis { u: across, v: cross(n, across), o })
}

/// **What family `si`'s boundary reads** (`MemoKey::boundary`): its stepping at `REPORT_UNIT`, by
/// its own number — one stepping is remembered for every drawing its stations read alike, however
/// the rest of each stands (`stepping`) — and the carry its statements say, or why it is not
/// stepped.  Every number of the drawing was read instead, so a point added anywhere, a round's
/// own, built again every body made of a family.
pub(super) fn boundary_reads(sk: &Sketch, si: usize) -> Vec<f64> {
    use super::reads::{digest_read, halves};
    match stepping(sk, si, REPORT_UNIT) {
        Ok(s) => [vec![0.0], halves(s.id).into(), digest_read(&format!("{:?}", stated_carry(sk, si))).into()].concat(),
        Err(why) => [vec![1.0], digest_read(&why).into()].concat(),
    }
}

/// **Each face family stepped, against what its stepping reads** (`stepping`).  Shared, copied
/// and forgotten as a `Memo` is.
#[derive(Debug, Default)]
pub struct Steppings(Rc<std::cell::RefCell<Remembered>>, Rc<Vec<(String, Rc<Stepping>)>>);

/// What `Steppings` holds: by solid and the bits of the unit, the key and the stepping.
type Remembered = std::collections::BTreeMap<(usize, u64), (String, Rc<Stepping>)>;

impl Clone for Steppings {
    fn clone(&self) -> Steppings {
        Steppings(Rc::new(self.0.as_ref().clone()), self.1.clone())
    }
}

impl Steppings {
    /// The steppings remembered for solid `si`, at each unit it was stepped at.
    pub fn of(&self, si: usize) -> Vec<Rc<Stepping>> {
        self.0.borrow().range((si, 0)..=(si, u64::MAX)).map(|(_, (_, s))| s.clone()).collect()
    }

    /// Forget every stepping.
    pub(crate) fn clear(&self) {
        self.0.borrow_mut().clear();
    }

    /// These steppings themselves, for a drawing changed only in what some solids read
    /// (`Caches::shared`).
    pub(crate) fn shared(&self) -> Steppings {
        Steppings(self.0.clone(), self.1.clone())
    }

    /// What is left once an elaboration ends: each march against what it was itself stepped from,
    /// not a later pass's drawing it stood for, which one read back steps for itself (#1980).
    pub(crate) fn settled(self) -> Steppings {
        let all = self.carried();
        let own = all.1.iter().filter(|(k, s)| crate::archive::digest_bytes(k.as_bytes()) == s.reads);
        Steppings(Default::default(), Rc::new(own.cloned().collect()))
    }

    /// Where each march an elaboration left was begun, in the order they are looked through
    /// (`Sketch::stepped_from`).
    pub fn started(&self) -> Vec<SteppedFrom> {
        self.1.iter().filter_map(|(_, s)| Some(s.home.as_ref()?.from.clone())).collect()
    }

    /// What the next pass of an elaboration starts from (`Memo::carried`).
    pub(crate) fn carried(self) -> Steppings {
        let held = self.0.borrow();
        let mut before: Vec<(String, Rc<Stepping>)> = held.values().cloned().collect();
        before.extend(self.1.iter().filter(|(k, _)| !held.values().any(|(now, _)| now == k)).cloned());
        drop(held);
        Steppings(self.0, Rc::new(before))
    }
}

/// **Family `si` stepped at `unit`, remembered against what the stepping reads** (#243): its
/// legs' parts of the drawing (`leg_part`), each written out whole, and what each leg reads
/// besides (`stepping_key`) — not every number of the drawing, which `Caches::family` keys on.
/// So a drawing that moved only where the stations do not reach steps none of its families
/// again: an elaboration's passes, each drawing the document again with more of its blocks run
/// over faces, stepped Benchy's hull four times, four seconds each, where it was drawn alike.
fn stepping(sk: &Sketch, si: usize, unit: f64) -> Result<Rc<Stepping>, String> {
    if !super::EVALUATES {
        return Err(super::UNEVALUATED.into());
    }
    let def = &sk.solids[si].def;
    let SolidDef::Family { station, over, under, .. } = def else {
        return Err("not a face family".into());
    };
    let (a, b) = over.pair();
    if !(a.is_finite() && b.is_finite() && a < b) {
        return Err("a face family needs a finite interval running forward".into());
    }
    let tol = crate::curve::flatness(unit);
    let alone = def.legs().len() == 1;
    let drawn = || def.legs().iter().map(|l| leg_part(sk, (station, *under), l, alone, tol))
        .collect::<Result<Vec<LegPart>, _>>();
    let mut parts = drawn()?;
    let key = stepping_key(def, unit, &parts);
    let slot = (si, unit.to_bits());
    // its own slot's first, then any other's: a pass that draws more solids before it moves its
    // index, and the key says nothing of where the drawing numbers it
    let known = {
        let kept = sk.caches.stepping.0.borrow();
        kept.get(&slot).into_iter().chain(kept.values()).chain(sk.caches.stepping.1.iter())
            .find(|(k, _)| *k == key).map(|(_, s)| s.clone())
    };
    if let Some(s) = known {
        sk.caches.stepping.0.borrow_mut().insert(slot, (key, s.clone()));
        return Ok(s);
    }
    // the drawing before it was solved, and solved: the station starts elsewhere, and stands at
    // home where it stood
    let home = home_of(def, unit, &mut parts);
    let known = home.as_ref().and_then(|now| {
        sk.caches.stepping.0.borrow().values().chain(sk.caches.stepping.1.iter()).map(|(_, s)| s)
            .find(|s| s.stands(now, &parts[0].part.sketch)).cloned()
    });
    if let Some(s) = known {
        sk.caches.stepping.0.borrow_mut().insert(slot, (key, s.clone()));
        return Ok(s);
    }
    let stepped = |key: &str, parts, mut home: Option<Home>| {
        let reads = crate::archive::digest_bytes(key.as_bytes());
        if let Some(home) = &mut home {
            home.from.reads = reads;
        }
        let family = super::Incremental::kept(sk, "march", reads, || march(def, unit, parts)).map(Rc::new);
        Rc::new(Stepping { family, walls: Default::default(), home, id: next_id(), reads })
    };
    // a drawing read back has none of the marches its elaboration left: the one that stands here is
    // begun again where that began it, and is that one to the bit (`Sketch::stepped_from`)
    if let Some(now) = &home {
        for from in sk.stepped_from.iter().filter(|f| f.home == now.from.home) {
            let mut there = drawn()?;
            from.start(&mut there[0].part.sketch);
            let began = stepping_key(def, unit, &there);
            if crate::archive::digest_bytes(began.as_bytes()) != from.reads { continue }
            let home = home_of(def, unit, &mut there);
            let s = stepped(&began, there, home);
            if s.stands(now, &parts[0].part.sketch) {
                sk.caches.stepping.0.borrow_mut().insert(slot, (key, s.clone()));
                return Ok(s);
            }
        }
    }
    let s = stepped(&key, parts, home);
    sk.caches.stepping.0.borrow_mut().insert(slot, (key, s.clone()));
    Ok(s)
}

/// How near two solves of one station leave each number, as a fraction of it (a unit more).
const HOME: f64 = 1e-9;

/// **Where the family's station stands solved at home**, and what its stepping reads but where
/// the station starts (`stepping_key`, the part's own unknowns and their scales left out) and the ways its triangles
/// are stated to turn, kept beside it (`Stepping::stands`): every station of the
/// march is solved on from the one at home, so two drawings alike in the rest whose stations
/// stand together there step alike, to a solve's rounding.  An elaboration steps a family of a
/// drawing not solved yet, and what is built after steps it of the same drawing solved.  `None`
/// for a chain, whose later legs start where they are drawn too, for a station that states a
/// rate, and where the station does not solve.
fn home_of(def: &SolidDef, unit: f64, parts: &mut [LegPart]) -> Option<Home> {
    if parts.len() != 1 || parts[0].rd.rated.is_some() {
        return None;
    }
    let LegPart { part, rd, .. } = &mut parts[0];
    let ps = &mut part.sketch;
    let came = ps.get_x();
    let whole: Vec<f64> = ps.params.iter().map(|p| p.scale).collect();
    let first = rd.first(ps, came[rd.held as usize], false, false);
    let x: Vec<f64> = ps.params.iter().filter(|p| !p.fixed).map(|p| p.value).collect();
    for p in ps.params.iter_mut().filter(|p| !p.fixed) {
        p.value = 0.0;
    }
    // (and what its unknowns are scaled by: a direction's scale is the size of what was drawn where
    // it was drawn, the start's again, and moves no solution)
    let scales: Vec<f64> = ps.params.iter_mut().map(|p| std::mem::replace(&mut p.scale, 1.0)).collect();
    let stated = [std::mem::take(&mut ps.orientations), std::mem::take(&mut ps.branches)];
    let reads = first.is_ok().then(|| stepping_key(def, unit, parts));
    let ps = &mut parts[0].part.sketch;
    let turns = stated.iter().rev().flatten().map(|(k, v)| (k.clone(), *v)).collect();
    [ps.orientations, ps.branches] = stated;
    for (p, scale) in ps.params.iter_mut().zip(scales) {
        p.scale = scale;
    }
    put(ps, &came);
    let (orientations, branches) = (ps.orientations.clone(), ps.branches.clone());
    reads.map(|reads| Home {
        // (what the stepping read is its own to say: `stepping`)
        from: SteppedFrom { home: crate::archive::digest_bytes(reads.as_bytes()), reads: 0, x: came,
                            scales: whole, orientations, branches },
        reads, x, turns })
}

/// What family `def`'s stepping at `unit` reads, `parts` its legs' parts: each part's drawing
/// written out whole (`Debug`, so nothing it holds is left out), and what each leg reads besides —
/// its face, running number and walls in the part, the unknowns of the drawing it holds, its
/// interval and flatness, and the frame and motion it rides on along a path — with the family's
/// interval and how each leg after the first meets the last.  None of it is where the drawing
/// numbers its entities, which another pass of an elaboration moves.
fn stepping_key(def: &SolidDef, unit: f64, parts: &[LegPart]) -> String {
    use std::fmt::Write;
    let SolidDef::Family { over, .. } = def else { return String::new() };
    let mut key = format!("{unit:?}|{over:?}|");
    for (k, (lp, leg)) in parts.iter().zip(def.legs()).enumerate() {
        let rd = &lp.rd;
        let along = rd.along.as_ref().map(|a| (&a.motion, &a.drawn_in));
        let twins: Vec<_> = twins(def).get(k.wrapping_sub(1)).map_or(Vec::new(), |pairs| {
            let before = &parts[k - 1].part;
            pairs.iter().map(|&(a, b)| (before.entity_in(a), lp.part.entity_in(b))).collect()
        });
        let _ = write!(key, "{}|{}|{}|{}|{:?}|{}|{}|{:?}|{:?}|{:?}|{:?}|{:?}|{:?}|{:?}|{:?}|",
                       leg.held, leg.at, leg.from, leg.to, rd.loops, rd.face, rd.held, rd.outer,
                       rd.tol, rd.span, rd.rated, along, lp.names, twins, lp.part.sketch);
    }
    key
}

/// The station's part of the drawing: everything the station is not held where the drawing
/// stands — the primitives' parameters, the planes' poses, the unknowns of the drawing — so the
/// part walked from its face (`Part::around_all`) stops at the geometry the station was given;
/// and the drawing's unknowns it was handed, by name, to hold at every station.
fn part_of(sk: &Sketch, face: u32, station: &[EntRef], prefix: &str) -> (Part, Vec<String>) {
    // a plane's normal moves with its plane, though it is minted where something reads it, under
    // no name of the station's (`Sketch::plane_normal`)
    let normals = station.iter().filter(|e| e.kind == EntKind::Frame)
        .filter_map(|e| sk.frames[e.i()].chart.as_ref()?.normal)
        .map(|n| EntRef::new(EntKind::Axis, n as usize));
    let inside: BTreeSet<EntRef> = station.iter().copied().chain(normals).collect();
    // what the station is made of moves with it, though something outside it shares it — a
    // closing edge another face of the instance made itself, over the station's own corners
    let own: BTreeSet<u32> = station.iter().flat_map(|&e| sk.entity_params(e)).collect();
    // where no one says an axis stands, holding it would say so
    let idle = sk.idle_places();
    let mut held = sk.clone();
    // a copy made to solve reads none of what the drawing remembers
    held.caches = Default::default();
    // a station a chain's later leg carries, which the drawing held where it was seeded, is
    // solved here (#363 S4): its rows and its freedom given back
    for &p in &sk.carried {
        held.params[p as usize].fixed = false;
    }
    for c in &mut held.constraints {
        c.carried = false;
    }
    for e in sk.primitives() {
        if inside.contains(&e) {
            continue;
        }
        let mut ps = sk.entity_params(e);
        ps.retain(|p| !own.contains(p));
        // a frame with axes is held by them and its place; a bare one has nothing to hold
        if let Some(pl) = (e.kind == EntKind::Frame).then(|| sk.frames[e.i()].chart.as_ref())
            .flatten() {
            ps.extend(pl.o);
            for ax in [pl.u, pl.v] {
                ps.extend(sk.axes[ax as usize].a);
                ps.extend(sk.axes[ax as usize].d);
            }
        }
        for p in ps.into_iter().filter(|p| !idle.contains(p)) {
            held.params[p as usize].fixed = true;
        }
    }
    for l in sk.lifts.iter().filter(|l| !inside.contains(&EntRef::point(l.point as usize))) {
        for &x in &l.x {
            held.params[x as usize].fixed = true;
        }
    }
    let mut outer = Vec::new();
    for (name, p) in sk.free_numbers().filter(|(n, _)| !n.starts_with(prefix)) {
        held.params[p as usize].fixed = true;
        outer.push(name.clone());
    }
    // the face and its edges, and the geometry the station's dimensions read (held, so tied to
    // nothing the walk follows)
    let f = &sk.faces[face as usize];
    let read = sk.held.iter().filter(|(n, _)| n.starts_with(prefix)).filter_map(|(_, h)| h.reads);
    let seeds: Vec<EntRef> = std::iter::once(EntRef::face(face as usize))
        .chain(f.boundaries().flat_map(|(edges, _)| edges.iter().copied()))
        .chain(read.map(|(e, _)| e))
        .collect();
    // (how what it is made of is drawn, construction or not, and the sheet it is drawn by, which an
    // object file leaves out, move no station: left out, so no key reads them)
    held.roles.clear();
    held.presentation = Default::default();
    (Part::around_all(&held, &seeds), outer)
}

/// **A family's walls by name**, as its exact boundary names them (`walk_face`): each leg's face's
/// edges, in the order they are written, under the leg's instance — the faces a block over the
/// family's faces runs over besides its caps (`faces::face_paths`), once each.
pub fn wall_names(sk: &Sketch, si: usize) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    for leg in sk.solids[si].def.legs() {
        let prefix = leg.held.contains('.').then(|| crate::model::station_prefix(leg.held))
            .unwrap_or_default();
        let Some(f) = sk.faces.get(leg.face as usize) else { continue };
        let scope = f.name.rsplit_once('.').map_or(String::new(), |(p, _)| format!("{p}."));
        let under = scope.strip_prefix(prefix.as_str()).unwrap_or("");
        let mut wall = 0;
        for (edges, edge_names) in f.boundaries() {
            for i in 0..edges.len() {
                let name = edge_names.get(i).cloned().unwrap_or_else(|| format!("e{wall}"));
                let name = crate::vocab::public_path(&format!("{under}{name}"));
                if !out.contains(&name) {
                    out.push(name);
                }
                wall += 1;
            }
        }
    }
    out
}

/// Each loop of face `fi` as walked (`profile::walk_loop`), each edge's wall, and the walls' names
/// under the instance `prefix`.
fn walk_face(sk: &Sketch, fi: usize, prefix: &str)
    -> Result<(Vec<Vec<Walked>>, Vec<String>), String> {
    let f = &sk.faces[fi];
    // the edges' names are the face's own scope's: under the instance, the section's path to them
    let scope = f.name.rsplit_once('.').map_or(String::new(), |(p, _)| format!("{p}."));
    let under = scope.strip_prefix(prefix).unwrap_or("");
    let mut loops = Vec::new();
    let mut names = Vec::new();
    for (edges, edge_names) in f.boundaries() {
        let lone = edges.len() == 1 && matches!(edges[0].kind, EntKind::Circle | EntKind::Curve);
        let ends: Vec<(EntRef, u32)> = if lone {
            vec![(edges[0], u32::MAX)]
        } else {
            super::profile::walk_loop(sk, edges)
                .ok_or("a section's loop is not walked end to end")?
                .into_iter().map(|(e, from, _)| (e, from)).collect()
        };
        let mut walked = Vec::new();
        for (i, (edge, from)) in ends.into_iter().enumerate() {
            let wall = names.len();
            let name = edge_names.get(i).cloned().unwrap_or_else(|| format!("e{wall}"));
            names.push(crate::vocab::public_path(&format!("{under}{name}")));
            walked.push(Walked { edge, from, wall });
        }
        loops.push(walked);
    }
    if names.iter().any(|n| n == "start" || n == "end") {
        return Err("edge name collides with a sweep cap (`start` or `end`); rename the source \
                    edge".into());
    }
    Ok((loops, names))
}

/// How many samples edge `w` needs to stray less than `tol` from itself: one for a line, a curve
/// by the sagitta rule the drawing is drawn by (`profile::arc_steps`).
fn needed(sk: &Sketch, w: &Walked, tol: f64) -> usize {
    let r = || sk.radius_value(w.edge).abs();
    match w.edge.kind {
        EntKind::Line => 1,
        EntKind::Circle => super::profile::arc_steps(r(), std::f64::consts::TAU, tol),
        EntKind::Arc => {
            let (a0, a1) = sk.arc_angles(w.edge.i());
            super::profile::arc_steps(r(), a1 - a0, tol)
        }
        EntKind::Spline => crate::curve::tessellate(sk, w.edge.i(), tol / crate::curve::FLATNESS_PX)
            .len().saturating_sub(1).clamp(4, 4096),
        _ => sk.curve_polyline_within(w.edge.i(), tol).len().saturating_sub(1).clamp(4, 4096),
    }
}

/// Edge `w` at `n` places on its run, from where the walk enters it up to (not at) where it
/// leaves: on the page of the plane it is drawn in.
fn sample(sk: &Sketch, w: &Walked, n: usize, out: &mut Vec<(f64, f64)>) {
    let frac = |k: usize| k as f64 / n as f64;
    let round = |c: (f64, f64), r: f64, start: f64, sweep: f64, out: &mut Vec<(f64, f64)>| {
        for k in 0..n {
            let (sn, cs) = (start + sweep * frac(k)).dsin_cos();
            out.push((c.0 + r * cs, c.1 + r * sn));
        }
    };
    match w.edge.kind {
        EntKind::Line => out.push(sk.point_xy(w.from as usize)),
        EntKind::Circle => {
            let c = sk.point_xy(sk.round_center(w.edge));
            round(c, sk.radius_value(w.edge).abs(), 0.0, std::f64::consts::TAU, out);
        }
        EntKind::Arc => {
            // how far an arc goes is the arc's; which way, the walk's (`profile::walk_edge`)
            let arc = &sk.arcs[w.edge.i()];
            let c = sk.point_xy(arc.center as usize);
            let (a0, a1) = sk.arc_angles(w.edge.i());
            let (start, sweep) = if w.from == arc.start { (a0, a1 - a0) } else { (a1, a0 - a1) };
            round(c, sk.radius_value(w.edge).abs(), start, sweep, out);
        }
        // a spline or a curve by its own parameter, the way the walk runs it; a closed curve
        // standing alone over its whole domain
        _ => {
            let [t0, t1] = super::profile::curved_span(sk, w.edge, w.from)
                .map_or_else(|| { let (a, b) = sk.curve_domain(w.edge.i()); [a, b] }, |(_, t)| t);
            for k in 0..n {
                out.push(super::profile::curved_point(sk, w.edge, t0 + (t1 - t0) * frac(k)));
            }
        }
    }
}

/// What the family reads off the part: its face, its running number's parameter, the loops as
/// walked, the unknowns of the drawing it holds, and the sheet's flatness and the interval it is
/// stepped over.
struct Reading {
    face: usize,
    held: u32,
    loops: Vec<Vec<Walked>>,
    /// The unknowns of the drawing the part was handed, held as they stand at every station.
    outer: Vec<String>,
    tol: f64,
    span: f64,
    /// Where the station states a rate along its running number (#339 D3), the flow it is
    /// integrated by from its home, marched once the home is solved (`start_flow`).
    rated: Option<String>,
    flow: std::cell::RefCell<super::rated::Shared>,
    /// Where the face rides on a frame along a path (#398 C), what carries it: the frame's
    /// motion, read off the drawing, the frame in the part, and its chart as the drawing has it.
    along: Option<Along>,
    /// The running number's name, and where in the interval a row is asked whether it reads it.
    running: (String, f64),
    /// What the running number does not reach (`follow::Still`), read once a station has solved:
    /// each station after solves the rest alone.  A deck well's waterline is four numbers moving
    /// over the thirteen hundred that place its walls' poles, solved with them each station over.
    /// Beside it, the statements known to read the number.
    still: std::cell::RefCell<Option<(Vec<u32>, crate::follow::Still)>>,
}

/// **A face drawn in a frame along a path** (#398 C): at each station it stands where the frame
/// does at the path's parameter, the station's running number — read off the station as drawn
/// in the frame (its chart where the part stands there) and carried to the frame's pose,
/// `M(s) · C_home · C(s)⁻¹`, so a frame that stands still in the part and one the station moves
/// are read alike.
///
/// **A face carried under one from where it is drawn** (`p in F at(under: m) s`, #243) rides on no
/// frame: what the part draws stands where the drawing does, and `M(s)` alone carries it.
struct Along {
    motion: crate::motion::Family,
    /// The frame it is drawn in, in the part, and its chart as the drawing has it.
    drawn_in: Option<(usize, crate::motion::Pose)>,
}

/// A plane's basis carried by the pose `m`.
fn moved(b: Basis, m: &crate::motion::Pose) -> Basis {
    Basis { o: m.point(b.o), u: m.vector(b.u), v: m.vector(b.v) }
}

/// The frame along a path the face `fi` rides on, where it rides on one alone: its index and its
/// motion's.
fn along_of(sk: &Sketch, fi: usize) -> Option<(usize, usize)> {
    let path = sk.carriers(EntRef::face(fi)).ok()?;
    let [f] = path.as_slice() else { return None };
    let m = sk.frames.get(*f as usize)?.joint.as_ref()?.motion? as usize;
    matches!(sk.motions.get(m)?.def, crate::model::MotionDef::Guided { .. })
        .then_some((*f as usize, m))
}

impl Reading {
    /// The station the part stands at now, its loops sampled `counts` times an edge.
    fn station(&self, sk: &Sketch, s: f64, counts: &[Vec<usize>]) -> Result<Station, String> {
        let plane = sk.faces[self.face].plane;
        let basis = plane.map_or(Basis::page(), |p| sk.basis(p as usize));
        let mut page = Vec::new();
        for (walked, n) in self.loops.iter().zip(counts) {
            let mut ring = Vec::new();
            for (w, &k) in walked.iter().zip(n) {
                sample(sk, w, k, &mut ring);
            }
            page.push(ring);
        }
        let mut world: Vec<Vec<V>> = page.iter()
            .map(|r| r.iter().map(|&(x, y)| basis.lift(x, y)).collect())
            .collect();
        let mut basis = basis;
        if let Some(m) = self.carried(sk, s)? {
            for p in world.iter_mut().flatten() {
                *p = m.point(*p);
            }
            basis = moved(basis, &m);
        }
        Ok(Station { s, basis, page, world, x: sk.get_x() })
    }

    /// Where a face drawn in a frame along a path stands at `s` against where the part draws it
    /// (#398 C): `M(s) · C_home · C(s)⁻¹` as one pose — `None` for a face that rides on none.
    fn carried(&self, sk: &Sketch, s: f64) -> Result<Option<crate::motion::Pose>, String> {
        let Some(a) = &self.along else { return Ok(None) };
        let at = a.motion.pose_at(s)?;
        Ok(Some(match a.drawn_in {
            Some((f, home)) => crate::motion::chart_pose(sk, f).inverse().then(home).then(at),
            None => at,
        }))
    }

    /// Each edge's count raised to what the part, where it stands, needs of it.
    fn need(&self, sk: &Sketch, counts: &mut [Vec<usize>]) {
        for (n, walked) in counts.iter_mut().zip(&self.loops) {
            for (k, w) in n.iter_mut().zip(walked) {
                *k = (*k).max(needed(sk, w, self.tol));
            }
        }
    }

    /// The station at `s`: integrated there, where it states a rate and its flow has been
    /// marched (no system: its rank is the flow's, checked at every step), else solved, warm from
    /// wherever the part stands — the compiled system, or why it does not solve.
    fn settle(&self, sk: &mut Sketch, s: f64) -> Result<Option<crate::system::System>, String> {
        if let Some(flow) = self.flow.borrow().0.clone() {
            flow.borrow_mut().put(sk, s)?;
            return Ok(None);
        }
        self.solve(sk, s).map(Some)
    }

    /// The station a leg starts from, at `s`: the drawn one, or the first of a leg carried on
    /// from the last (`carry_over`), solved and held to the rule every other is.  A carried leg
    /// whose station states a rate (#363 S4) has its home where the last leg's flow ended: its
    /// rows met from the state carried across the joint, its rows `initially` no rows of it (they
    /// hold at the drawn station alone), and its rank the flow's, so no regularity is asked.
    fn first(&self, sk: &mut Sketch, s: f64, carried: bool, regular: bool)
        -> Result<(), String> {
        if !(carried && self.rated.is_some()) {
            let mut sys = self.solve(sk, s)?;
            return if regular { Self::regular(&mut sys, sk) } else { Ok(()) };
        }
        for c in sk.constraints.iter_mut().filter(|c| c.initially) {
            c.claim = true;
        }
        self.solve(sk, s).map(|_| ())
    }

    /// The flow of a station that states a rate, marched from its home where the part stands,
    /// solved, over `(from, to)` — or the one `given`, marched already — nothing for one that
    /// states none.
    fn start_flow(&self, sk: &Sketch, from: f64, to: f64, given: &super::rated::Shared)
        -> Result<(), String> {
        let Some(held) = &self.rated else { return Ok(()) };
        let flow = match &given.0 {
            Some(f) => f.clone(),
            None => {
                let home = sk.params[self.held as usize].value;
                let f = super::rated::Flow::march(sk, held, home, from, to)?;
                std::rc::Rc::new(std::cell::RefCell::new(f))
            }
        };
        *self.flow.borrow_mut() = super::rated::Shared(Some(flow));
        Ok(())
    }

    /// Solve the station at `s`, warm from wherever the part stands: the compiled system, or why
    /// it does not solve.
    fn solve(&self, sk: &mut Sketch, s: f64) -> Result<crate::system::System, String> {
        use crate::follow::{self, Still};
        let known = self.still.borrow_mut().take();
        let none = Still::default();
        let outer: Vec<u32> =
            self.outer.iter().filter_map(|n| sk.free_vars.get(n).copied()).collect();
        let sys = follow::settle(sk, self.held, s, &outer,
                                 known.as_ref().map_or(&none, |(_, still)| still));
        // a row found reading the running number after all is a reader from here on
        let missed = known.as_ref().map(|(_, still)| still.missed.take()).unwrap_or_default();
        *self.still.borrow_mut() = match known {
            Some(k) if missed.is_empty() => Some(k),
            k if sys.is_ok() => {
                let (name, elsewhere) = &self.running;
                let mut readers = k.map_or_else(|| follow::readers(sk, name), |(r, _)| r);
                readers.extend(missed);
                let still = Still::of(sk, self.held, &readers, *elsewhere, &[]);
                Some((readers, still))
            }
            _ => None,
        };
        sys
    }

    /// Whether the station `sys` solved is regular: of full column rank, no freedom left and no
    /// equation lost — asked only of a station the step keeps, since the rank is the dear part.
    fn regular(sys: &mut crate::system::System, sk: &Sketch) -> Result<(), String> {
        match crate::follow::short(sys, sk) {
            Some(n) => Err(format!("is not held: {n} degree{} of freedom",
                                   if n == 1 { "" } else { "s" })),
            None => Ok(()),
        }
    }
}

/// Put the part back where station `st` stood.
fn restore(sk: &mut Sketch, st: &Station) {
    put(sk, &st.x);
}

/// Put the part's parameters at `x`.
fn put(sk: &mut Sketch, x: &[f64]) {
    for (p, &v) in sk.params.iter_mut().zip(x) {
        p.value = v;
    }
}

/// Start the part's solve at `s` where the stations solved at `a` and `b` (each its running
/// number and its parameters) carry it, along the line through them.
fn carry(sk: &mut Sketch, (sa, xa): (f64, &[f64]), (sb, xb): (f64, &[f64]), s: f64) {
    let k = (s - sb) / (sb - sa);
    for ((p, &xa), &xb) in sk.params.iter_mut().zip(xa).zip(xb) {
        if !p.fixed {
            p.value = xb + k * (xb - xa);
        }
    }
}

/// The Lagrange weights of a piece's stations are the kernel's (`brep::family::weights`).
pub(super) use crate::brep::family::weights;

/// The polynomial through stations `from`, read at `s`, of what `pick` reads of each.
fn mix(from: &[&Station], w: &[f64], pick: &dyn Fn(&Station) -> V) -> V {
    std::array::from_fn(|k| from.iter().zip(w).map(|(st, w)| w * pick(st)[k]).sum())
}

/// Every sample of the polynomial through stations `from`, read at `s`, in space.
fn world_at(from: &[&Station], w: &[f64]) -> Vec<Vec<V>> {
    (0..from[0].world.len()).map(|l| {
        (0..from[0].world[l].len()).map(|i| mix(from, w, &|st| st.world[l][i])).collect()
    }).collect()
}

/// The polynomial through stations `from`, read at `s`: every sample and the plane, a station no
/// solve stood at — one filled in between, or an end read as the limit of those before it.
fn through(from: &[&Station], s: f64) -> Result<Station, String> {
    let w = weights(&from.iter().map(|st| st.s).collect::<Vec<_>>(), s);
    let world = world_at(from, &w);
    let o = mix(from, &w, &|st| st.basis.o);
    let basis = Basis::explicit(mix(from, &w, &|st| st.basis.u), mix(from, &w, &|st| st.basis.v))
        .map(|bs| Basis { o, ..bs })
        .ok_or("its plane comes out of no direction")?;
    let page = world.iter().map(|r| r.iter().map(|&p| basis.view_coords(p)).collect()).collect();
    Ok(Station { s, basis, page, world, x: Vec::new() })
}

/// How far the samples of `st` stand from where the cubic through the four stations before it
/// carries them: an estimate, by the ratio of a cubic's extrapolation error to its interpolation
/// error, of how far a cubic through four such stations strays between them.
fn cubic_error(before: &[&Station], st: &Station) -> f64 {
    let w = weights(&before.iter().map(|b| b.s).collect::<Vec<_>>(), st.s);
    let off = world_at(before, &w).iter().flatten().zip(st.world.iter().flatten())
        .map(|(p, q)| norm(sub(*p, *q))).fold(0.0f64, f64::max);
    // extrapolating a step past four stations a step apart errs by h⁴|P⁗|; interpolating within
    // the middle of them, by 9/384 of that
    off * 9.0 / 384.0
}

/// The stations from `start` (solved, the part standing there) on to the end `to`, each warm from
/// where the stations before it carry it, and as far apart as a cubic through four of them stays
/// within the flatness between them; `before` the station on the other side of `start`, where
/// there is one.  Each kept station raises `need` to what its edges ask (`Reading::need`).
/// Whether the end would not solve, so the stations closed in on it to be carried there, comes
/// back beside them (`limit`).
fn run(
    sk: &mut Sketch,
    rd: &Reading,
    start: &Station,
    before: Option<&Station>,
    to: f64,
    counts: &[Vec<usize>],
    need: &mut [Vec<usize>],
) -> Result<(Vec<Station>, bool), String> {
    let dir = (to - start.s).signum();
    let (coarsest, finest) = (rd.span * COARSEST, rd.span * FINEST);
    let mut h = rd.span * FIRST_STEP;
    // the stations so far, `before` and `start` first: a step is judged by the four before it
    let mut trail: Vec<Station> = before.into_iter().cloned().chain([start.clone()]).collect();
    let skip = trail.len();
    // where the end will not solve: the stations close in on it, to be carried to it
    let mut closing = false;
    loop {
        let prev = trail.last().expect("the run starts somewhere");
        let left = (to - prev.s) * dir;
        if left <= 0.0 || trail.len() - skip >= MAX_STATIONS {
            break;
        }
        if closing && left <= rd.span * LIMIT_GAP {
            if trail.len() < 3 {
                return Err("its end does not solve, and no station stands near enough to read \
                            it from".into());
            }
            break;
        }
        let step = if closing { left / 2.0 } else { h.min(left) };
        let s = if step >= left { to } else { prev.s + dir * step };
        // the solve starts where the last two stations carry it
        restore(sk, prev);
        if let [.., a, b] = trail.as_slice() {
            carry(sk, (a.s, &a.x), (b.s, &b.x), s);
        }
        let settled = rd.settle(sk, s).and_then(|sys| {
            let st = rd.station(sk, s, counts)?;
            // a step whose stations stray from the cubic through the four before is halved
            let n = trail.len();
            if !closing && n >= 4 {
                let last: Vec<&Station> = trail[n - 4..].iter().collect();
                let e = cubic_error(&last, &st);
                if e > rd.tol && step > finest {
                    return Ok(None);
                }
                let grow = if e > 0.0 { (rd.tol / e).dpowf(0.25) * 0.9 } else { 2.0 };
                h = (step * grow.clamp(0.5, 2.0)).clamp(finest, coarsest);
            } else if !closing {
                h = (step * 1.5).min(coarsest);
            }
            if let Some(mut sys) = sys {
                Reading::regular(&mut sys, sk)?;
            }
            Ok(Some(st))
        });
        match settled {
            Ok(Some(st)) => {
                rd.need(sk, need);
                trail.push(st);
            }
            Ok(None) => h = step / 2.0,
            Err(why) if closing => {
                let (to, s) = (num(to), num(s));
                return Err(format!("the stations closing in on its end at {to} do not solve: the \
                                    station at {s} {why}"))
            }
            // only an end may lose rank: it is read as the limit of the stations closing in
            Err(_) if s == to => closing = true,
            Err(_) if step > finest => h = step / 2.0,
            Err(why) => return Err(format!("the station at {} {why}", num(s))),
        }
    }
    Ok((trail.split_off(skip), closing))
}

/// The end `to` read as the limit of the last three of `stations` closing in on it (finding 9):
/// every sample, and the plane, carried quadratically to the end.  A vanished section comes out
/// its apex, a vanished edge a point.
fn limit(stations: &[Station], to: f64) -> Result<Station, String> {
    let n = stations.len();
    through(&[&stations[n - 3], &stations[n - 2], &stations[n - 1]], to)
}

/// The solved stations filled in between (`through`, a cubic over the four nearest) as finely as
/// the chord rule asks of the samples' runs — the sagitta of a step within `tol`, as an arc is cut
/// — and, within the budget of samples times stations (`FACETED`), as a wall's twist asks of its
/// quads.
fn densify(solved: Vec<Station>, tol: f64, samples: usize) -> Result<Vec<Station>, String> {
    let n = solved.len();
    if n < 4 {
        return Ok(solved);
    }
    // per interval, how many steps its runs ask for, and its twist
    let (mut runs, mut twists) = (Vec::with_capacity(n - 1), Vec::with_capacity(n - 1));
    for k in 0..n - 1 {
        let (a, b) = (&solved[k], &solved[k + 1]);
        let c = if k + 2 < n { &solved[k + 2] } else { &solved[k - 1] };
        let (h1, h2) = (b.s - a.s, c.s - b.s);
        let (mut run, mut worst) = (0.0f64, 0.0f64);
        for l in 0..a.world.len() {
            let m = a.world[l].len();
            for i in 0..m {
                // the run's second difference; its sagitta over a step h1 is |P''| h1² / 8
                let (pa, pb, pc) = (a.world[l][i], b.world[l][i], c.world[l][i]);
                let d2: V = std::array::from_fn(|q| {
                    2.0 * ((pc[q] - pb[q]) / h2 - (pb[q] - pa[q]) / h1) / (h1 + h2)
                });
                run = run.max((norm(d2) * h1 * h1 / 8.0 / tol).sqrt());
                // how far the quad's fourth corner stands off the plane of the other three: a
                // twisted wall, which its fan meets an eighth of that from the ruled patch
                let j = (i + 1) % m;
                let (qb, qc) = (a.world[l][j], b.world[l][j]);
                let along = cross(sub(qb, pa), sub(pb, pa));
                if let Some(n) = plane::unit(along) {
                    worst = worst.max(dot(sub(sub(qc, qb), sub(pb, pa)), n).abs() / (8.0 * tol));
                }
            }
        }
        runs.push(run.ceil().max(1.0));
        twists.push(worst.ceil().max(1.0));
    }
    // the runs' steps are owed, to `MAX_STATIONS`; the twist's are taken within the budget (no
    // less than what the runs took), each interval's cut in proportion past it
    let fit = |want: &[f64], room: f64| {
        let total: f64 = want.iter().sum();
        (if total > room { room / total } else { 1.0 }, total.min(room))
    };
    let (runs_scale, owed) = fit(&runs, MAX_STATIONS as f64);
    let (twist_scale, _) = fit(&twists, ((FACETED / samples.max(1)) as f64).max(owed));
    let steps: Vec<usize> = runs.iter().zip(&twists)
        .map(|(r, t)| (r * runs_scale).max(t * twist_scale).floor().max(1.0) as usize)
        .collect();
    let mut filled: Vec<Vec<Station>> = Vec::with_capacity(n - 1);
    for (k, &m) in steps.iter().enumerate() {
        let lo = k.saturating_sub(1).min(n - 4);
        let near: Vec<&Station> = solved[lo..lo + 4].iter().collect();
        let (a, b) = (solved[k].s, solved[k + 1].s);
        filled.push((1..m).map(|j| through(&near, a + (b - a) * j as f64 / m as f64))
            .collect::<Result<_, _>>()?);
    }
    let mut out = Vec::with_capacity(n + steps.iter().sum::<usize>());
    for (st, between) in solved.into_iter().zip(filled.into_iter().map(Some).chain([None])) {
        out.push(st);
        out.extend(between.into_iter().flatten());
    }
    Ok(out)
}

/// One leg's station read off its part (#243 L4: a family over a chain is one leg a link; over
/// one path, the one): the part, what is read of it, and the walls' names.
struct LegPart {
    part: Part,
    rd: Reading,
    names: Vec<String>,
}

/// The part leg `leg` of family `si` is solved over, and what the family reads of it, stepped at
/// the flatness `tol`.  `alone` where it is the family's one leg: a frame that cannot turn there is
/// solved, not integrated (`rated::rested`), which a chain's leg, whose frame is carried on, is not.
fn leg_part(sk: &Sketch, (station, under): (&[EntRef], Option<u32>), leg: &Leg, alone: bool, tol: f64)
    -> Result<LegPart, String> {
    // a declared parameter the drawing itself runs over (#398 B) stands under no instance
    let prefix = leg.held.contains('.').then(|| crate::model::station_prefix(leg.held))
        .unwrap_or_default();
    let (mut part, outer) = part_of(sk, leg.face, station, &prefix);
    if alone {
        super::rated::rested(&mut part.sketch, leg.held);
    }
    let pf = part.entity_in(EntRef::face(leg.face as usize))
        .ok_or("the station's face is not in its part")?.i();
    let held = part.sketch.held.get(leg.held).ok_or("its running number is not held")?.param;
    let (loops, names) = walk_face(&part.sketch, pf, &prefix)?;
    let rated = super::rated::states_rates(&part.sketch, leg.held).then(|| leg.held.to_string());
    if rated.is_none() && part.sketch.constraints.iter().any(|c| c.initially) {
        return Err("its station states rows `initially` and no rate along its running number: \
                    only a station integrated from its home has one".into());
    }
    // a face drawn in a frame along a path stands where the frame does (#398 C)
    let along = match (under, along_of(sk, leg.face as usize)) {
        // carried by one from where it is drawn, or drawn in one
        (Some(m), _) => {
            Some(Along { motion: crate::motion::Family::read(sk, m as usize)?, drawn_in: None })
        }
        (None, Some((f, m))) => Some(Along {
            motion: crate::motion::Family::read(sk, m)?,
            drawn_in: Some((part.entity_in(EntRef::frame(f))
                .ok_or("the face's frame is not in its part")?.i(),
                crate::motion::chart_pose(sk, f))),
        }),
        (None, None) => None,
    };
    let rd = Reading { face: pf, held, loops, outer, tol, span: leg.to - leg.from, rated,
                       flow: Default::default(), along,
                       running: (leg.held.to_string(), leg.from
                                 + (leg.to - leg.from) * crate::follow::ELSEWHERE),
                       still: Default::default() };
    Ok(LegPart { part, rd, names })
}

/// **Where one link meets the next** (#243 L4): leg `to`'s part started where leg `from`'s
/// stands, each entity of its station (`FamilyLeg::ents`, paired by name) put where its twin in
/// the other is — a point at the same place in space, and its lift on it, a plane in the same
/// pose, a radius the same — so the next link's first station is solved from the last one's, and
/// the branch the drawing chose on the first link is the one carried along the chain.  Fixed
/// parameters are left as they stand: what the part holds is the drawing's.
fn carry_over(from: &LegPart, to: &mut LegPart, pairs: &[(EntRef, EntRef)]) {
    // each pair as the parts have it, read before either is written
    let pairs: Vec<(EntRef, EntRef)> = pairs.iter()
        .filter_map(|&(ea, eb)| Some((from.part.entity_in(ea)?, to.part.entity_in(eb)?)))
        .collect();
    let (a, b) = (&from.part.sketch, &mut to.part.sketch);
    let set = |b: &mut Sketch, p: u32, v: f64| {
        let q = &mut b.params[p as usize];
        if !q.fixed && v.is_finite() {
            q.value = v;
        }
    };
    for (pa, pb) in pairs {
        if pa.kind != pb.kind {
            continue;
        }
        match pa.kind {
            EntKind::Point => {
                let w = a.world_point(pa.i());
                let q = b.points[pb.i()].clone();
                match (q.z, q.plane) {
                    (Some(z), _) => {
                        for (p, v) in [q.x, q.y, z].into_iter().zip(w) {
                            set(b, p, v);
                        }
                    }
                    (None, Some(pl)) => {
                        let (x, y) = b.basis(pl as usize).view_coords(w);
                        set(b, q.x, x);
                        set(b, q.y, y);
                    }
                    (None, None) => {}
                }
            }
            EntKind::Frame => {
                let (pl, ql) = (a.frames[pa.i()].clone(), b.frames[pb.i()].clone());
                let copy = |b: &mut Sketch, xs: [u32; 3], ys: [u32; 3]| {
                    for (x, y) in xs.into_iter().zip(ys) {
                        set(b, y, a.params[x as usize].value);
                    }
                };
                copy(b, pl.o, ql.o);
                for (u, v) in [(pl.u, ql.u), (pl.v, ql.v)] {
                    let (au, bv) = (a.axes[u as usize].clone(), b.axes[v as usize].clone());
                    copy(b, au.a, bv.a);
                    copy(b, au.d, bv.d);
                }
            }
            // a line is its ends, which are points of the station themselves
            EntKind::Line => {}
            _ => {
                let (xs, ys) = (a.entity_params(pa), b.entity_params(pb));
                if xs.len() == ys.len() {
                    for (x, y) in xs.into_iter().zip(ys) {
                        set(b, y, a.params[x as usize].value);
                    }
                }
            }
        }
    }
    // a point drawn in a plane is read in space by its lift, which is no entity to pair: stood on
    // its point again, or the solve that brings it there turns a frame free to turn (a rated one)
    for k in 0..b.lifts.len() {
        let (p, xs) = (b.lifts[k].point as usize, b.lifts[k].x);
        for (x, v) in xs.into_iter().zip(b.world_point(p)) {
            set(b, x, v);
        }
    }
}

/// A leg stepped: its solved stations in order of its own running number, the drawn one's
/// index, whether either end would not solve (to be read as its limit), and the samples its
/// edges need.
struct Stepped {
    stations: Vec<Station>,
    drawn: usize,
    limits: [bool; 2],
    /// The samples the stations were read at, and what their edges came to need.
    counts: Vec<Vec<usize>>,
    need: Vec<Vec<usize>>,
}

/// One leg stepped (see the module): the drawn station, the runs up to its end and down to its
/// start, each edge's samples raised to what every station asks of it.  A leg after the first
/// of a chain (`carried`, its part started where the leg before ended: `carry_over`) is run from
/// its start instead, the station there solved first.
fn step(lp: &mut LegPart, leg: &Leg, carried: bool) -> Result<Stepped, String> {
    let rd = &lp.rd;
    let ps = &mut lp.part.sketch;
    // the drawn station, or the first of a leg carried on from the last, held to the rule every
    // other is
    let first = if carried { leg.from } else { ps.params[rd.held as usize].value };
    rd.first(ps, first, carried, true)
        .map_err(|why| format!("the station at {} {why}", num(first + leg.at)))?;
    // a station that states a rate is integrated from here, its home (#339 D3)
    rd.start_flow(ps, leg.from, leg.to, &Default::default())?;
    let counts: Vec<Vec<usize>> = rd.loops.iter().map(|l| vec![0; l.len()]).collect();
    let mut need = counts.clone();
    rd.need(ps, &mut need);
    let counts = need.clone();
    let centre = rd.station(ps, first, &counts)?;
    let (up, up_limit) = run(ps, rd, &centre, None, leg.to, &counts, &mut need)?;
    if carried {
        let stations = std::iter::once(centre).chain(up).collect();
        return Ok(Stepped { stations, drawn: 0, limits: [false, up_limit], counts, need });
    }
    restore(ps, &centre);
    let (down, down_limit) = run(ps, rd, &centre, up.first(), leg.from, &counts, &mut need)?;
    let drawn = down.len();
    let stations = down.into_iter().rev().chain(std::iter::once(centre)).chain(up).collect();
    Ok(Stepped { stations, drawn, limits: [down_limit, up_limit], counts, need })
}

/// Whether two legs' stations are one section: the same walls, loop by loop.
fn one_section(a: &LegPart, b: &LegPart) -> bool {
    a.names == b.names && a.rd.loops.iter().map(Vec::len).eq(b.rd.loops.iter().map(Vec::len))
}

/// Each pair of entities two neighbouring legs' stations correspond by (`FamilyLeg::ents`).
fn twins(def: &SolidDef) -> Vec<Vec<(EntRef, EntRef)>> {
    let SolidDef::Family { legs, .. } = def else { return Vec::new() };
    legs.windows(2).map(|w| w[0].ents.iter().copied().zip(w[1].ents.iter().copied()).collect())
        .collect()
}

/// **The family stepped** (see the module): each leg's part, its drawn station and the runs to
/// its ends, the samples settled across every leg, each end that would not solve read as its
/// limit, and the stations judged — over a chain, the legs joined where one link meets the next,
/// the station there solved on both and kept once.
fn march(def: &SolidDef, unit: f64, mut parts: Vec<LegPart>) -> Result<Family, String> {
    let legs = def.legs();
    let tol = crate::curve::flatness(unit);
    if parts.iter().any(|p| !one_section(&parts[0], p)) {
        return Err("the stations on the chain's links are not one section: their edges differ"
            .into());
    }
    // each leg after the first started where the one before it ends
    let pairs = twins(def);
    let mut stepped: Vec<Stepped> = Vec::with_capacity(legs.len());
    for k in 0..legs.len() {
        if k > 0 {
            // only the family's own ends are limits, never where one link meets the next
            if stepped[k - 1].limits[1] {
                return Err(format!("the station at {}, where one link of its chain meets the \
                                    next, does not solve", num(legs[k].at + legs[k].from)));
            }
            let end = stepped[k - 1].stations.last().ok_or("a leg has no stations")?;
            let (before, after) = parts.split_at_mut(k);
            put(&mut before[k - 1].part.sketch, &end.x);
            carry_over(&before[k - 1], &mut after[0], &pairs[k - 1]);
        }
        stepped.push(step(&mut parts[k], &legs[k], k > 0)?);
    }
    // every edge sampled as finely as its finest station on any leg needs, and each station
    // read there again
    let mut need = stepped[0].need.clone();
    for st in &stepped[1..] {
        for (n, m) in need.iter_mut().zip(&st.need) {
            for (x, &y) in n.iter_mut().zip(m) {
                *x = (*x).max(y);
            }
        }
    }
    let mut solved: Vec<Vec<Station>> = Vec::with_capacity(legs.len());
    let mut drawn = 0;
    for (k, ((lp, st), leg)) in parts.iter_mut().zip(&mut stepped).zip(&legs).enumerate() {
        let (rd, ps) = (&lp.rd, &mut lp.part.sketch);
        if st.counts != need {
            for station in &mut st.stations {
                restore(ps, station);
                *station = rd.station(ps, station.s, &need)?;
            }
        }
        let mut stations = std::mem::take(&mut st.stations);
        // an end that would not solve read as the limit of the stations closing in on it (a
        // carried leg has no `down`, and only the last an `up`: refused above)
        let [down, up] = st.limits;
        if down {
            let near: Vec<Station> = stations[..3].iter().rev().cloned().collect();
            stations.insert(0, limit(&near, leg.from)?);
        }
        if up {
            stations.push(limit(&stations, leg.to)?);
        }
        if k == 0 {
            drawn = st.drawn + usize::from(down);
        }
        for station in &mut stations {
            station.s += leg.at;
        }
        solved.push(stations);
    }
    let steps = parts[0].rd.loops.iter().zip(&need).map(|(walked, n)| {
        walked.iter().zip(n).flat_map(|(w, &k)| {
            let curved = !matches!(w.edge.kind, EntKind::Line);
            std::iter::repeat_n((w.wall, curved), k)
        }).collect()
    }).collect();
    let names = parts[0].names.clone();
    let flows = parts.iter().map(|p| p.rd.flow.borrow().clone()).collect();
    let mut fam = Family { stations: joined(solved.clone()), steps, names, cw: Vec::new(),
                           forward: true, tol, flows };
    fam.judge(drawn)?;
    let samples = fam.steps.iter().map(Vec::len).sum();
    let filled = solved.into_iter().map(|leg| densify(leg, tol, samples))
        .collect::<Result<Vec<_>, _>>()?;
    fam.stations = joined(filled);
    fam.ahead()?;
    Ok(fam)
}

/// The legs' stations as one run: where one leg ends the next begins, at the station both
/// solved, kept once.
fn joined(legs: Vec<Vec<Station>>) -> Vec<Station> {
    let mut out: Vec<Station> = Vec::new();
    for leg in legs {
        let skip = usize::from(out.last().zip(leg.first()).is_some_and(|(a, b)| a.s == b.s));
        out.extend(leg.into_iter().skip(skip));
    }
    out
}

impl Family {
    /// How near two samples are to be one: a station's end of a vanished edge, an apex.
    fn near(&self) -> f64 {
        self.tol * 1e-3
    }

    /// A station's loop as a polygon on its plane's page, coincident samples run together: what
    /// an end whose edge has vanished comes to.  An end's are run together within the sheet's
    /// flatness, where an edge solved to nothing stands as near nothing as the solve leaves it.
    fn poly(&self, k: usize, l: usize) -> FacePoly {
        let st = &self.stations[k];
        let near = if k == 0 || k + 1 == self.stations.len() { self.tol } else { self.near() };
        let apart = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).dhypot(a.1 - b.1);
        let mut pts: Vec<(f64, f64)> = Vec::new();
        let mut of = Vec::new();
        for (i, &p) in st.page[l].iter().enumerate() {
            if pts.last().is_some_and(|&q| apart(q, p) <= near) {
                continue;
            }
            pts.push(p);
            of.push(self.steps[l][i]);
        }
        while pts.len() > 1 && apart(pts[0], pts[pts.len() - 1]) <= near {
            pts.pop();
            of.pop();
        }
        // what a loop is asked here is its shape, never its edges' names
        FacePoly { pts, of, names: Vec::new(), basis: st.basis }
    }

    /// Hold every solved station to the station's topology (see the module), and read which way
    /// each loop runs at the drawn one, `drawn`.
    fn judge(&mut self, drawn: usize) -> Result<(), String> {
        let (n, tol) = (self.stations.len(), self.tol);
        if n < 2 {
            return Err("a face family needs more than one station".into());
        }
        let loops = self.steps.len();
        self.cw = (0..loops).map(|l| self.poly(drawn, l).area() < 0.0).collect();
        let area_tol = tol * tol;
        let edges: Vec<Vec<(usize, usize, usize)>> = (0..loops).map(|l| self.edges(l)).collect();
        // each edge's run at the station before, to tell one turned over
        let mut was: Vec<Vec<(f64, V)>> = Vec::new();
        for k in 0..n {
            let end = k == 0 || k == n - 1;
            let s = num(self.stations[k].s);
            let polys: Vec<FacePoly> = (0..loops).map(|l| self.poly(k, l)).collect();
            for (l, p) in polys.iter().enumerate() {
                let what = if l == 0 { "its section".to_string() } else { format!("its hole {l}") };
                // an end may lose an edge, or the whole section to its apex; nothing else may
                let area = p.area();
                if end && (p.pts.len() < 3 || area.abs() <= area_tol) {
                    continue;
                }
                if !p.valid() {
                    return Err(format!("{what} crosses itself or collapses at the station at {s}"));
                }
                if (area < 0.0) != self.cw[l] {
                    return Err(format!("{what} turns over at the station at {s}"));
                }
                // a hole inside the section, and apart from every hole before it
                if l > 0 && polys[0].pts.len() >= 3 {
                    let q = &polys[0];
                    let apart = polys[1..l].iter().filter(|h| h.pts.len() >= 3).all(|h| {
                        !section::loops_touch(h, p) && !section::inside_loop(h, p.pts[0])
                            && !section::inside_loop(p, h.pts[0])
                    });
                    if section::loops_touch(q, p) || !section::inside_loop(q, p.pts[0]) || !apart {
                        return Err(format!("{what} touches or leaves the section, or another \
                                            hole, at the station at {s}"));
                    }
                }
            }
            // an edge lost inside the interval, or turned over from one station to the next
            let mut runs = Vec::with_capacity(loops);
            for (l, edges) in edges.iter().enumerate() {
                let ring = &self.stations[k].world[l];
                let mut here = Vec::with_capacity(edges.len());
                for (e, &(wall, from, to)) in edges.iter().enumerate() {
                    let length: f64 =
                        (from..to).map(|i| norm(sub(ring[(i + 1) % ring.len()], ring[i]))).sum();
                    let chord = sub(ring[to % ring.len()], ring[from]);
                    let name = &self.names[wall];
                    if !end && length <= tol {
                        return Err(format!("the edge `{name}` vanishes at the station at {s}: \
                                            only an end may lose an edge"));
                    }
                    if let Some(&(before, then)) = was.get(l).and_then(|w| w.get(e)) {
                        let turned = dot(chord, then) < 0.0 && to - from == 1;
                        if length > tol && before > tol && turned {
                            let before = num(self.stations[k - 1].s);
                            return Err(format!("the edge `{name}` turns over between the \
                                                stations at {before} and {s}"));
                        }
                    }
                    here.push((length, chord));
                }
                runs.push(here);
            }
            was = runs;
        }
        Ok(())
    }

    /// Per loop, per sample, whether it is on the line each station turns into the next about, at
    /// every station: it sweeps nothing there, and is ahead of nothing.
    fn hinged(&self) -> Vec<Vec<bool>> {
        let first = &self.stations[0].world;
        let size = first.iter().flatten().map(|&p| norm(sub(p, first[0][0]))).fold(0.0, f64::max);
        let on = |b: &Basis, p: V| dot(b.normal(), sub(p, b.o)).abs() <= HINGED * size;
        first.iter().enumerate().map(|(l, ring)| (0..ring.len()).map(|i| {
            self.stations.windows(2).all(|w| {
                on(&w[0].basis, w[1].world[l][i]) && on(&w[1].basis, w[0].world[l][i])
            })
        }).collect()).collect()
    }

    /// The swept volume may not cross itself: each station wholly ahead of the one before, but for
    /// what is on the line it turns about (`hinged`), on the side the family moves to — and which
    /// side that is, read at the middle.
    fn ahead(&mut self) -> Result<(), String> {
        let n = self.stations.len();
        let (tol, gap) = (self.tol, self.near());
        let mid = (n / 2).min(n - 2);
        let (b, next) = (&self.stations[mid].basis, &self.stations[mid + 1]);
        let pts: Vec<&V> = next.world.iter().flatten().collect();
        let off: Vec<f64> = pts.iter().map(|&&p| dot(b.normal(), sub(p, b.o))).collect();
        let ahead = off.iter().sum::<f64>() / off.len().max(1) as f64;
        if ahead.abs() <= tol {
            if off.iter().any(|&d| d > tol) && off.iter().any(|&d| d < -tol) {
                let (a, b) = (num(self.stations[mid].s), num(next.s));
                return Err(format!("the swept volume crosses itself between the stations at {a} \
                                    and {b}: the line its section turns about runs through the \
                                    section, so one side of it is swept on and the other back"));
            }
            return Err("its section does not move off its own plane: a face family sweeps a solid \
                        only where its stations stand one behind the next".into());
        }
        self.forward = ahead > 0.0;
        let sign = if self.forward { 1.0 } else { -1.0 };
        let hinged = self.hinged();
        let moving = |st: &Station| -> Vec<V> {
            st.world.iter().zip(&hinged).flat_map(|(ring, hinged)| {
                ring.iter().zip(hinged).filter(|(_, on)| !**on).map(|(&p, _)| p)
            }).collect()
        };
        for k in 0..n - 1 {
            let (here, next) = (&self.stations[k], &self.stations[k + 1]);
            let (nh, nn) = (here.basis.normal(), next.basis.normal());
            let behind = moving(next).iter()
                .any(|&p| sign * dot(nh, sub(p, here.basis.o)) <= gap)
                || moving(here).iter()
                    .any(|&p| sign * dot(nn, sub(p, next.basis.o)) >= -gap);
            if behind {
                let (a, b) = (num(here.s), num(next.s));
                return Err(format!("the swept volume crosses itself between the stations at {a} \
                                    and {b}: the section reaches past its path's centre of \
                                    curvature, or turns back"));
            }
        }
        Ok(())
    }

    /// Each edge of loop `l`: its wall, the sample it starts at and the one past its last.
    fn edges(&self, l: usize) -> Vec<(usize, usize, usize)> {
        let mut at = 0;
        self.steps[l].chunk_by(|a, b| a.0 == b.0).map(|run| {
            at += run.len();
            (run[0].0, at - run.len(), at)
        }).collect()
    }

    /// The family faceted, in coordinates about `origin`: the two ends capped (`start`, `end`), a
    /// vanished one left open to its apex, and each wall the quads between neighbouring stations'
    /// samples, split where they do not lie flat.
    pub(crate) fn primitive(&self, origin: V, name: &str) -> Prim {
        let (tol, near) = (self.tol, self.near());
        let mut faces: Vec<String> = vec!["start".into(), "end".into()];
        faces.extend(self.names.iter().cloned());
        let mut facets: Vec<Facet> = Vec::new();
        // which facets meet the caps' strips, whose corners stand on the walls' edges there
        let mut edge_row: Vec<bool> = Vec::new();
        let mut push = |pts: Vec<V>, face: usize, smooth: bool, reverse: bool, row: bool| {
            let mut pts: Vec<V> = pts.into_iter().map(|p| sub(p, origin)).collect();
            pts.dedup_by(|a, b| norm(sub(*a, *b)) <= near);
            while pts.len() > 1 && norm(sub(pts[0], pts[pts.len() - 1])) <= near {
                pts.pop();
            }
            if pts.len() < 3 {
                return;
            }
            if reverse {
                pts.reverse();
            }
            if let Some(n) = facet_normal(&pts) {
                facets.push(Facet { pts: pts.into(), n, face, smooth });
                edge_row.push(row);
            }
        };
        let last = self.stations.len() - 1;
        let loops = self.steps.len();
        for (k, face, reverse) in [(0, 0, self.forward), (last, 1, !self.forward)] {
            let st = &self.stations[k];
            let polys: Vec<FacePoly> = (0..loops).map(|l| self.poly(k, l)).collect();
            if polys[0].pts.len() < 3 || polys[0].area() == 0.0 {
                continue;
            }
            let rings: Vec<&FacePoly> = polys.iter().filter(|p| p.pts.len() >= 3).collect();
            for quad in super::profile::cap(&rings) {
                let pts = quad.iter().map(|&(x, y)| st.basis.lift(x, y)).collect();
                push(pts, face, false, reverse, true);
            }
        }
        for l in 0..loops {
            let reverse = ((!self.forward) != (l > 0)) != self.cw[l];
            let m = self.steps[l].len();
            for k in 0..last {
                let row = k == 0 || k + 1 == last;
                let (p, q) = (&self.stations[k].world[l], &self.stations[k + 1].world[l]);
                for i in 0..m {
                    let j = (i + 1) % m;
                    let (wall, curved) = self.steps[l][i];
                    let (a, b, c, d) = (p[i], p[j], q[j], q[i]);
                    let normal = cross(sub(b, a), sub(c, a));
                    let off = dot(normal, sub(d, a)).abs();
                    let planar = off <= norm(normal) * norm(sub(d, a)) * 1e-10;
                    if planar {
                        push(vec![a, b, c, d], wall + 2, curved, reverse, row);
                    } else if off <= norm(normal) * tol {
                        push(vec![a, b, c], wall + 2, curved, reverse, row);
                        push(vec![a, c, d], wall + 2, curved, reverse, row);
                    } else {
                        // a twisted quad fanned from its middle: the four triangles hold the
                        // ruled patch's volume, where a diagonal would err to one side of it
                        let m: V = std::array::from_fn(|q| (a[q] + b[q] + c[q] + d[q]) / 4.0);
                        for (x, y) in [(a, b), (b, c), (c, d), (d, a)] {
                            push(vec![x, y, m], wall + 2, curved, reverse, row);
                        }
                    }
                }
            }
        }
        // a wall whose facets do not all lie in one plane is a curved face, its joints the
        // tessellation's
        let mut normal: Vec<Option<V>> = vec![None; faces.len()];
        let mut flat = vec![true; faces.len()];
        for f in &facets {
            match normal[f.face] {
                None => normal[f.face] = Some(f.n),
                Some(n) if dot(n, f.n) < 1.0 - 1e-9 => flat[f.face] = false,
                Some(_) => {}
            }
        }
        for f in &mut facets {
            f.smooth |= f.face >= 2 && !flat[f.face];
        }
        // the caps' strips cut the walls' edges at the ends: join those subdivisions before the
        // seams are read — only there, since a wall's quads meet their neighbours corner to corner
        let at_ends: Vec<usize> = (0..facets.len()).filter(|&i| edge_row[i]).collect();
        let none: std::sync::Arc<str> = "".into();
        let pieces: Vec<_> = at_ends.iter().map(|&i| crate::csg::Piece {
            pts: facets[i].pts.clone(),
            n: facets[i].n,
            path: none.clone(),
            prim: i,
            smooth: facets[i].smooth,
        }).collect();
        // (a sliver the weld folds back on itself encloses nothing, and is not among them)
        for &i in &at_ends {
            facets[i].pts = Default::default();
        }
        for piece in crate::mesh::weld(&pieces) {
            facets[piece.prim].pts = piece.pts;
        }
        facets.retain(|f| !f.pts.is_empty());
        finish(facets, faces, name)
    }
}

/// How near the walls' polynomials must pass what they are fitted to, and the longest piece they
/// span, are the kernel's (`brep::family::EXACT`, `LONGEST_PIECE`).
pub(super) use crate::brep::family::{EXACT, LONGEST_PIECE};

/// Where between a piece's nodes the station is solved again to check its polynomials, as a
/// fraction of the piece: beyond the fifth node, where interpolation on Gauss–Lobatto points errs
/// most.
const CHECKED_AT: f64 = 0.94;

/// Per loop, per edge in walk order, what the edge is (`brep::family::Run`) and whether it runs
/// round alone.
type Runs = Vec<Vec<(Run, bool)>>;

/// Per loop, per edge in walk order, the edge's numbers where the part stands
/// (`brep::family::Run`).
type Numbers = Vec<Vec<Vec<f64>>>;

/// A station the walls are read from: its running number, the part's parameters there, and its
/// edges' numbers.
#[derive(Clone)]
struct Node {
    s: f64,
    x: Vec<f64>,
    numbers: Numbers,
}

/// What each edge is, and whether it runs round alone; a traced curve has no exact wall yet.
fn runs(sk: &Sketch, rd: &Reading) -> Result<Runs, String> {
    rd.loops.iter().map(|walked| walked.iter().map(|w| Ok(match w.edge.kind {
        EntKind::Line => (Run::Line, false),
        EntKind::Circle => (Run::Round, true),
        EntKind::Arc => (Run::Round, false),
        EntKind::Spline => {
            if let Some(why) = sk.beside_refused(w.edge.i()) {
                return Err(why);
            }
            let sp = &sk.splines[w.edge.i()];
            let (knots, weights) = (sp.knots.clone(), sp.weights.clone());
            (Run::Spline { degree: crate::curve::DEGREE, knots, weights }, false)
        }
        _ => return Err("a face family's section holds a traced curve, whose wall has no exact \
                         surface yet".to_string()),
    })).collect()).collect()
}

/// Each edge's numbers where the part stands at `s`: on its plane's page, lifted — and carried to
/// where a frame along a path puts it (#398 C).
fn numbers(sk: &Sketch, rd: &Reading, s: f64) -> Result<Numbers, String> {
    let plane = sk.faces[rd.face].plane;
    let basis = plane.map_or(Basis::page(), |p| sk.basis(p as usize));
    let basis = match rd.carried(sk, s)? {
        Some(m) => moved(basis, &m),
        None => basis,
    };
    let point = |q: (f64, f64)| basis.lift(q.0, q.1);
    let vector = |x: f64, y: f64| sub(basis.lift(x, y), basis.lift(0.0, 0.0));
    Ok(rd.loops.iter().map(|walked| walked.iter().map(|w| {
        let mut n: Vec<f64> = Vec::new();
        match w.edge.kind {
            EntKind::Line => {
                let l = &sk.lines[w.edge.i()];
                let to = if l.p1 == w.from { l.p2 } else { l.p1 };
                n.extend(point(sk.point_xy(w.from as usize)));
                n.extend(point(sk.point_xy(to as usize)));
            }
            EntKind::Circle | EntKind::Arc => {
                let c = sk.point_xy(sk.round_center(w.edge));
                let r = sk.radius_value(w.edge).abs();
                // where the walk enters it and how far it turns, as `sample` reads it
                let (start, sweep) = if w.edge.kind == EntKind::Circle {
                    (0.0, std::f64::consts::TAU)
                } else {
                    let arc = &sk.arcs[w.edge.i()];
                    let (a0, a1) = sk.arc_angles(w.edge.i());
                    if w.from == arc.start { (a0, a1 - a0) } else { (a1, a0 - a1) }
                };
                let (sn, cs) = start.dsin_cos();
                n.extend(point(c));
                n.extend(vector(r * cs, r * sn));
                n.extend(vector(-r * sn, r * cs));
                n.push(sweep);
            }
            // a spline (`runs` refuses anything else)
            _ => {
                for &c in &sk.splines[w.edge.i()].ctrl {
                    n.extend(point(sk.point_xy(c as usize)));
                }
                let whole = || { let (a, b) = sk.curve_domain(w.edge.i()); [a, b] };
                let span = super::profile::curved_span(sk, w.edge, w.from);
                n.extend(span.map_or_else(whole, |(_, t)| t));
            }
        }
        n
    }).collect()).collect())
}

/// How far the edges of `got` stand from those of `want`, at five places along each.
fn apart(runs: &Runs, got: &Numbers, want: &Numbers) -> f64 {
    let mut worst = 0.0f64;
    for (l, edges) in runs.iter().enumerate() {
        for (e, (run, _)) in edges.iter().enumerate() {
            for j in 0..=4 {
                let u = j as f64 / 4.0;
                let (p, q) = (run.at(&got[l][e], u).0, run.at(&want[l][e], u).0);
                worst = worst.max(norm(sub(p, q)));
            }
        }
    }
    worst
}

/// The section's size where the part stands, by the spread of its edges.
fn spread(runs: &Runs, numbers: &Numbers) -> f64 {
    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for (edges, kinds) in numbers.iter().zip(runs) {
        for (n, (run, _)) in edges.iter().zip(kinds) {
            for j in 0..=4 {
                let p = run.at(n, j as f64 / 4.0).0;
                for k in 0..3 {
                    lo[k] = lo[k].min(p[k]);
                    hi[k] = hi[k].max(p[k]);
                }
            }
        }
    }
    norm(sub(hi, lo))
}

/// One piece of the interval as run: its span the way it was run, and its six nodes.
struct Piece {
    span: [f64; 2],
    nodes: Vec<Node>,
}

/// **An arc shrunk to a point at an end turns through the limit of its turns** (#243): a point has
/// no turn, and what the solve leaves there (a corner of `square_to_circle`, a quarter turn at every
/// station, came out 260°) is no number of the wall's — run into the last piece's polynomials it
/// carried the arc's end off its neighbour's between the nodes, and the pieces were cut to nothing
/// closing in on it. Read off the piece's other nodes, `at` theirs and the end's.
fn limit_turns(runs: &Runs, at: &[f64; 6], nodes: &mut [Node], vanish: f64) {
    let (before, end) = nodes.split_at_mut(5);
    for (l, edges) in runs.iter().enumerate() {
        for (e, (run, _)) in edges.iter().enumerate() {
            let n = &mut end[0].numbers[l][e];
            let long = |k: usize| norm([n[k], n[k + 1], n[k + 2]]);
            if !matches!(run, Run::Round) || long(3).max(long(6)) > vanish {
                continue;
            }
            n[9] = (0..5).map(|i| {
                let w: f64 = (0..5).filter(|&j| j != i)
                    .map(|j| (at[5] - at[j]) / (at[i] - at[j])).product();
                w * before[i].numbers[l][e][9]
            }).sum();
        }
    }
}

/// How near a piece's end a place on a spline stands at a knot to be there, as a fraction of the
/// spline's domain: the knot the piece was ended at, to the solve's own rounding.
const AT_KNOT: f64 = 1e-9;

/// **A place on a spline the stations run along**: the spline's inner knots, and where the place is
/// read.
struct Place {
    /// The knots between the spline's ends, each once, and how long its domain is.
    knots: Vec<f64>,
    long: f64,
    at: Stands,
}

/// Where a place on a spline is read: a statement's own number (`Constraint::curve_contact`), or
/// the `row`th spline a traced body holds a point on, read at the statement's place on the body
/// (`traced::on_spline`) — a pole of a sheet's row at a height, `skin at v`.
enum Stands {
    Own(u32),
    Traced { body: usize, place: [u32; 2], row: usize },
}

impl Place {
    /// Every place the part's statements hold a point at, on a spline of more than one span.
    fn all(sk: &Sketch) -> Vec<Place> {
        let on = |knots: &[f64], at: Stands| {
            let d = crate::curve::DEGREE;
            let (a, b) = (knots[d], knots[knots.len() - 1 - d]);
            let mut knots: Vec<f64> = knots.iter().copied().filter(|&k| k > a && k < b).collect();
            knots.dedup();
            (!knots.is_empty()).then_some(Place { knots, long: b - a, at })
        };
        sk.constraints.iter().flat_map(|c| {
            if let Some((i, t)) = c.curve_contact() {
                return on(&sk.splines[i].knots, Stands::Own(t)).into_iter().collect::<Vec<_>>();
            }
            let Some((body, place)) = c.traced_place() else { return Vec::new() };
            crate::traced::spline_knots(sk, body).into_iter().enumerate()
                .filter_map(|(row, knots)| on(&knots, Stands::Traced { body, place, row }))
                .collect()
        }).collect()
    }

    /// Where it stands as the part does: no number where its body does not solve there.
    fn read(&self, sk: &Sketch) -> f64 {
        let value = |p: u32| sk.params[p as usize].value;
        match self.at {
            Stands::Own(t) => value(t),
            Stands::Traced { body, place, row } => {
                crate::traced::on_spline(sk, body, place.map(value), row).unwrap_or(f64::NAN)
            }
        }
    }
}

/// **The first knot a place passes over `nodes`**, `on` where each place stands at each: the place,
/// the knot, and the first of the two nodes it is passed between.  One the piece starts or ends at
/// is none it passes.
fn passed(places: &[Place], on: &[Vec<f64>]) -> Option<(usize, f64, usize)> {
    let mut out: Option<(f64, usize, f64, usize)> = None;
    for (i, place) in places.iter().enumerate() {
        let at = |j: usize| on[j][i];
        for &k in &place.knots {
            if [at(0), at(on.len() - 1)].iter().any(|t| (t - k).abs() <= AT_KNOT * place.long) {
                continue;
            }
            let Some(j) = (1..on.len()).find(|&j| (at(j - 1) - k) * (at(j) - k) < 0.0) else {
                continue;
            };
            // how far along the nodes, by the line between the two
            let along = j as f64 + (k - at(j - 1)) / (at(j) - at(j - 1));
            if out.is_none_or(|o| along < o.0) {
                out = Some((along, i, k, j - 1));
            }
        }
    }
    out.map(|(_, i, k, j)| (i, k, j))
}

/// The running number at which `place` stands at the knot `k`, between the stations solved at `a`
/// and `b`, where it stands at `at`, either side of it: by the false position, an end kept twice
/// weighed by half.  None where a station between them does not solve.
fn at_knot(sk: &mut Sketch, rd: &Reading, place: &Place, k: f64, (a, b): (&Node, &Node),
           at: [f64; 2]) -> Option<f64> {
    let (mut lo, mut hi) = ((a.s, at[0] - k), (b.s, at[1] - k));
    let (up, mut s) = (hi.1 > 0.0, a.s);
    let mut side = 0;
    // (a bracket within one piece is down to its rounding in some ten)
    for _ in 0..64 {
        let next = (lo.0 * hi.1 - hi.0 * lo.1) / (hi.1 - lo.1);
        if !next.is_finite() || (next - s).abs() <= f64::EPSILON * rd.span {
            break;
        }
        s = next;
        put(sk, &a.x);
        carry(sk, (a.s, &a.x), (b.s, &b.x), s);
        rd.settle(sk, s).ok()?;
        let off = place.read(sk) - k;
        if !off.is_finite() {
            return None;
        }
        if off == 0.0 {
            break;
        }
        if (off > 0.0) == up {
            hi = (s, off);
            if side == 1 { lo.1 *= 0.5 }
            side = 1;
        } else {
            lo = (s, off);
            if side == -1 { hi.1 *= 0.5 }
            side = -1;
        }
    }
    Some(s)
}

/// The pieces from the node the part stands at (`start`) on to the end `to`, each as long as its
/// polynomials stay within `tol` of a station solved between its nodes; an end that will not solve
/// read as its limit (the last piece's nodes stop `LIMIT_GAP` short of it), and an arc no longer
/// than `vanish` there turned through the limit of its turns (`limit_turns`).
///
/// **A piece ends where a place on a spline passes a knot** (`passed`): the stations are smooth to
/// either side of it and no polynomial runs over it.  Left to the check alone, a piece lay across
/// it wherever the lengths before it had come to, themselves read off misses down in the rounding:
/// a drawing moved by a few parts in `1e15` moved the wall there within its bar still, and the
/// wall's offset, which reads its slope, by `9e-7` mm (#1633).
fn pieces(sk: &mut Sketch, rd: &Reading, runs: &Runs, start: Node, to: f64, tol: f64, vanish: f64)
    -> Result<Vec<Piece>, String> {
    use crate::brep::family::NODES;
    let dir = (to - start.s).signum();
    let (longest, finest) = (rd.span * LONGEST_PIECE, rd.span * FINEST);
    let mut h = rd.span * COARSEST;
    let mut here = start;
    // the node before `here`, so each solve starts where the two carry it
    let mut before: Option<Node> = None;
    let mut out = Vec::new();
    // the places on splines the stations run along, and where each stands at `here`
    let places = Place::all(sk);
    put(sk, &here.x);
    let mut here_on: Vec<f64> = places.iter().map(|p| p.read(sk)).collect();
    // where the next piece ends at the latest: a knot found ahead (`passed`)
    let mut knot: Option<f64> = None;
    while (to - here.s) * dir > rd.span * 1e-12 {
        let stop = knot.unwrap_or(to);
        let left = (stop - here.s) * dir;
        let step = h.min(left);
        let end = if step >= left { stop } else { here.s + dir * step };
        let mut limit = false;
        let kept = 'tries: loop {
            // the nodes, the last stopping short of an end read as its limit
            let reach = if limit { end - dir * rd.span * LIMIT_GAP } else { end };
            let at = NODES.map(|t| here.s + (reach - here.s) * (t + 1.0) / 2.0);
            let mut nodes = vec![here.clone()];
            let mut on = vec![here_on.clone()];
            for (i, &s) in at.iter().enumerate().skip(1) {
                let last = nodes.last().unwrap();
                put(sk, &last.x);
                if let Some(a) = if i >= 2 { nodes.get(i - 2) } else { before.as_ref() } {
                    carry(sk, (a.s, &a.x), (last.s, &last.x), s);
                }
                match rd.settle(sk, s) {
                    Ok(_) => {
                        nodes.push(Node { s, x: sk.get_x(), numbers: numbers(sk, rd, s)? });
                        on.push(places.iter().map(|p| p.read(sk)).collect());
                    }
                    // an end that will not solve is read as its limit
                    Err(_) if i == 5 && end == to && !limit => { limit = true; continue 'tries; }
                    Err(_) if step > finest && !limit => { h = step / 2.0; break 'tries None; }
                    Err(why) => return Err(format!("the station at {} {why}", num(s))),
                }
            }
            if let Some((i, k, j)) = passed(&places, &on) {
                let (between, at) = ((&nodes[j], &nodes[j + 1]), [on[j][i], on[j + 1][i]]);
                if let Some(s) = at_knot(sk, rd, &places[i], k, between, at) {
                    // (one no nearer than the piece's own ends moves neither)
                    if (s - here.s) * dir > rd.span * 1e-12 && (end - s) * dir > rd.span * 1e-12 {
                        knot = Some(s);
                        break 'tries None;
                    }
                }
            }
            if end == to {
                limit_turns(runs, &at, &mut nodes, vanish);
            }
            // a station solved between the last two nodes, held to the polynomials
            let s = here.s + (reach - here.s) * CHECKED_AT;
            put(sk, &nodes[5].x);
            carry(sk, (nodes[4].s, &nodes[4].x), (nodes[5].s, &nodes[5].x), s);
            let check = match rd.settle(sk, s).and_then(|_| numbers(sk, rd, s)) {
                Ok(c) => c,
                Err(_) if step > finest => { h = step / 2.0; break 'tries None; }
                Err(why) => return Err(format!("the station at {} {why}", num(s))),
            };
            let w = weights(&at, s);
            let carried: Numbers = check.iter().enumerate().map(|(l, edges)| {
                edges.iter().enumerate().map(|(e, n)| (0..n.len()).map(|q| {
                    (0..6).map(|i| w[i] * nodes[i].numbers[l][e][q]).sum()
                }).collect()).collect()
            }).collect();
            let miss = apart(runs, &carried, &check);
            let grow = if miss > 0.0 { 0.9 * (tol / miss).dpowf(1.0 / 6.0) } else { 2.0 };
            if miss > tol && step > finest && !limit {
                h = step * grow.clamp(0.1, 0.5);
                break 'tries None;
            }
            if miss > tol * 1e3 {
                return Err(format!("its stations do not run smoothly between {} and {}: the \
                                    walls' polynomials miss a station between them by {}",
                                   num(here.s), num(end), num(miss)));
            }
            // (a piece cut short at a knot says nothing against the length the next is tried at)
            let short = if Some(end) == knot { h } else { finest };
            h = (step * grow.clamp(0.5, 2.0)).clamp(short, longest);
            here_on = on.pop().unwrap();
            break 'tries Some(Piece { span: [here.s, end], nodes });
        };
        let Some(piece) = kept else { continue };
        if Some(piece.span[1]) == knot { knot = None }
        // past an end read as its limit, nothing is left to run
        if piece.span[1] == to {
            out.push(piece);
            break;
        }
        before = Some(piece.nodes[4].clone());
        here = piece.nodes[5].clone();
        out.push(piece);
    }
    Ok(out)
}

/// **The family's walls, exact** (#243 L2), as the recipe's `family` node carries them (in model
/// units): the faceted family judged first (its stations' topology, their rank, the swept volume),
/// then the station run from the middle to each end in pieces whose polynomials hold to a station
/// solved between their nodes within `EXACT` of the section's size.  Read once of a stepping
/// (`Stepping::walls`), which reads nothing of the drawing the stepping does not: the carry the
/// statements say is read of the drawing each time.
pub(crate) fn walls(sk: &Sketch, si: usize) -> Result<Walls, String> {
    let stepping = stepping(sk, si, REPORT_UNIT)?;
    let fam = stepping.family.clone()?;
    let walls = stepping.walls.get_or_init(|| {
        super::Incremental::kept(sk, "walls", stepping.reads, || {
            stepped_walls(sk, si, &fam, stepping.home.as_ref().map(|h| &h.from))
        }).map(Rc::new)
    }).clone()?;
    Ok(Walls { carry: stated_carry(sk, si), ..(*walls).clone() })
}

/// Whether each leg of family `si` is integrated from its home (`rated::Flow`), one that states a
/// rate its frame has not already at rest (`rated::rested`), rather than solved at every station.
pub fn integrated(sk: &Sketch, si: usize) -> Result<Vec<bool>, String> {
    let def = &sk.solids[si].def;
    let SolidDef::Family { station, under, .. } = def else {
        return Err("not a face family".into());
    };
    let legs = def.legs();
    legs.iter().map(|l| Ok(leg_part(sk, (station, *under), l, legs.len() == 1, 1.0)?.rd.rated.is_some()))
        .collect()
}

/// `walls` over the family stepped, `fam`, but for the carry: run on from where its march was begun,
/// `from`, which the drawing `sk` may stand a rounding off (`Stepping::stands`), so they are the
/// march's alone.
fn stepped_walls(sk: &Sketch, si: usize, fam: &Family, from: Option<&SteppedFrom>) -> Result<Walls, String> {
    let def = &sk.solids[si].def;
    let SolidDef::Family { station, under, .. } = def else {
        return Err("not a face family".into());
    };
    // each leg run in pieces, the legs one after the next in the family's running number — one
    // section on every leg, as the stepping has judged (`march`), so the first's walls
    let mut ordered: Vec<Piece> = Vec::new();
    let mut walls: Option<(Runs, Vec<String>)> = None;
    let pairs = twins(def);
    // the leg before, standing where it ends: where the next starts (`carry_over`)
    let mut before: Option<LegPart> = None;
    let alone = def.legs().len() == 1;
    for (k, leg) in def.legs().into_iter().enumerate() {
        let mut lp = leg_part(sk, (station, *under), &leg, alone, fam.tol)?;
        let carried = before.is_some();
        if let Some(from) = from {
            from.start(&mut lp.part.sketch);
        }
        if let Some(b) = &before {
            carry_over(b, &mut lp, &pairs[k - 1]);
        }
        let ps = &mut lp.part.sketch;
        let rd = &lp.rd;
        let runs = runs(ps, rd)?;
        let first = if carried { leg.from } else { ps.params[rd.held as usize].value };
        rd.first(ps, first, carried, false)
            .map_err(|why| format!("the station at {} {why}", num(first + leg.at)))?;
        let flow = fam.flows.get(k).cloned().unwrap_or_default();
        rd.start_flow(ps, leg.from, leg.to, &flow)?;
        // an integrated station starts where its flow does, the one the stepping marched
        if rd.rated.is_some() {
            rd.settle(ps, first)
                .map_err(|why| format!("the station at {} {why}", num(first + leg.at)))?;
        }
        let centre = Node { s: first, x: ps.get_x(), numbers: numbers(ps, rd, first)? };
        let tol = EXACT * spread(&runs, &centre.numbers).max(f64::MIN_POSITIVE);
        let up = pieces(ps, rd, &runs, centre.clone(), leg.to, tol, fam.tol)?;
        let down = if carried { Vec::new() } else { pieces(ps, rd, &runs, centre, leg.from, tol, fam.tol)? };
        // the part left where the leg ends, for the next to start from
        if let Some(end) = up.last().and_then(|p| p.nodes.last()) {
            put(ps, &end.x);
        }
        // the pieces in order of the running number, each run down turned round
        ordered.extend(down.into_iter().rev().map(|mut p| {
            p.span.reverse();
            p.nodes.reverse();
            p
        }).chain(up).map(|mut p| {
            p.span = p.span.map(|s| s + leg.at);
            for n in &mut p.nodes {
                n.s += leg.at;
            }
            p
        }));
        if walls.is_none() {
            walls = Some((runs, lp.names.clone()));
        }
        before = Some(lp);
    }
    let (runs, names) = walls.ok_or("a face family has no legs")?;
    let spans = ordered.iter().map(|p| p.span).collect();
    let at = ordered.iter().map(|p| std::array::from_fn(|i| p.nodes[i].s)).collect();
    let mut names = names.into_iter();
    let loops = runs.iter().enumerate().map(|(l, edges)| {
        edges.iter().enumerate().map(|(e, (run, closed))| FamilyWall {
            name: names.next().unwrap_or_default(),
            run: run.clone(),
            closed: *closed,
            nodes: ordered.iter().flat_map(|p| &p.nodes).map(|n| n.numbers[l][e].clone())
                .collect(),
        }).collect()
    }).collect();
    Ok(Walls { spans, at, vanish: fam.tol, loops, carry: None })
}

/// **A family its statements say a motion carries** (#366 S3): one whose every row reading its
/// running number is a point carried by one motion (`CKind::CarriedPoint`) to a roll stated affine
/// in that number as it is written (`expr::Ast::affine_in`, #391 S5: never as sampled), the motion
/// one turn or screw about one axis, or one slide — `std.stations.Helix`'s,
/// `std.stations.OnHelix`'s and any frame `at(under: m) a·s + b`.  It is that motion's sweep of its
/// section: the carry over the family's interval, its first rim the start, which `brep::family`
/// builds the walls on — exact by the statement, the axis, the turn and the rise the motion's own —
/// where it reads the stations for one otherwise.  Recognised by what is stated, never by a word's
/// name; every wall is still held to the general one there, so a section the statements leave tied
/// to something the motion does not carry is built wall by wall.  `None` for a family over a chain,
/// one that states a rate, and one any other row reads the running number of.
fn stated_carry(sk: &Sketch, si: usize) -> Option<crate::brep::geom::Carry> {
    use crate::constraints::Arg;
    use crate::expr::Aff;
    let SolidDef::Family { over, legs, .. } = &sk.solids[si].def else { return None };
    let held = &over.name;
    if legs.len() > 1 || super::rated::states_rates(sk, held) {
        return None;
    }
    let hp = sk.held.get(held)?.param;
    let env = |s: f64| -> BTreeMap<String, Aff> {
        sk.held.iter().map(|(n, h)| {
            let v = if n == held { s } else { sk.params[h.param as usize].value };
            (n.clone(), Aff::of_dim(v, h.dim))
        }).collect()
    };
    // the roll each carried row states, at the family's ends and its middle (radians)
    let (a, b) = over.pair();
    let ss = [a, (a + b) / 2.0, b];
    let mut said: Option<(usize, [f64; 3])> = None;
    for c in sk.constraints.iter().filter(|c| c.states_rows()) {
        let pinned = c.args.iter().any(|x| *x == Arg::Param(hp))
            || c.free.is_some_and(|f| f.param == hp);
        let reads = |t: &&str| {
            crate::expr::parse_in(t, sk.units).is_ok_and(|p| p.body.deps().contains(held))
        };
        let texts: Vec<&str> = c.args.iter().filter_map(|x| match x {
            Arg::Expr(e) => Some(e.text.as_str()),
            _ => None,
        }).filter(reads).collect();
        if !pinned && texts.is_empty() {
            continue;
        }
        if pinned || c.free.is_some() || !c.kind.reads_motion() || !c.stated_roll() {
            return None;
        }
        let Arg::Ent(m) = c.args[2] else { return None };
        let body = crate::expr::parse_in(texts[0], sk.units).ok()?.body;
        // affine in the running number as it is written (#391 S5): a law that is not — a cam's,
        // however it reads at the ends and the middle — is no motion's own sweep
        if !body.affine_in(held) {
            return None;
        }
        let mut roll = [0.0; 3];
        for (r, &s) in roll.iter_mut().zip(&ss) {
            let v = crate::expr::eval(&body, &env(s)).ok()?.number()?;
            *r = crate::expr::to_arg_units(crate::constraints::SpecKind::Angle, v);
        }
        let alike = |p: &[f64; 3], q: &[f64; 3]| p.iter().zip(q)
            .all(|(x, y)| (x - y).abs() <= 1e-12 * (1.0 + x.abs()));
        match &said {
            None => said = Some((m.i(), roll)),
            Some((m0, r0)) if *m0 == m.i() && alike(r0, &roll) => {}
            _ => return None,
        }
    }
    let (m, roll) = said?;
    let turn = roll[2] - roll[0];
    let motion = crate::motion::Family::read(sk, m).ok()?;
    let tau = std::f64::consts::TAU;
    if let Some(s) = motion.turning() {
        return Some(crate::brep::geom::Carry::Screw {
            center: s.origin,
            axis: s.axis,
            angle: s.ratio * turn,
            advance: s.advance * turn / tau,
        });
    }
    let (d, advance) = motion.sliding()?;
    Some(crate::brep::geom::Carry::Line { delta: d.map(|x| x * advance * turn / tau) })
}

/// A face family's walls as the recipe writes them (`walls`): every point in millimetres about the
/// origin written about, every direction in millimetres, an arc's sweep and a spline's span as
/// they stand.
pub(crate) fn family(f: &Walls, w: &crate::brep::recipe::Writer) -> Walls {
    let numbers = |run: &Run, n: &[f64]| -> Vec<f64> {
        let (pts, dirs, _) = run.shape(n.len());
        let mut out = n.to_vec();
        for i in 0..pts + dirs {
            let v: V = std::array::from_fn(|k| n[3 * i + k] * w.scale);
            let v = if i < pts { w.moved(v) } else { v };
            out[3 * i..3 * i + 3].copy_from_slice(&v);
        }
        out
    };
    let loops = f.loops.iter().map(|walls| walls.iter().map(|wall| FamilyWall {
        name: wall.name.clone(), run: wall.run.clone(), closed: wall.closed,
        nodes: wall.nodes.iter().map(|n| numbers(&wall.run, n)).collect(),
    }).collect()).collect();
    // the motion carrying it, where the statements say one (#366): a point moved and scaled, a
    // direction as it is, a length scaled
    Walls { spans: f.spans.clone(), at: f.at.clone(), vanish: f.vanish * w.scale, loops,
        carry: f.carry.map(|c| super::cad::carry(c, w)) }
}
