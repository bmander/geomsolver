//! Continuous volume sweeps of explicit one-Lipschitz material fields.
#[allow(unused_imports)]
use crate::fmath::Det;
use super::{SpatialField,Error,I,V,OperandId,Query,Reading,Source,Want,memo::{self,Grid,Memo}};
use crate::{interval::minimum::{self,Minimum,Options,Stop},motion::{Family,MotionBounds},roots::{brent,Least}};
use std::{collections::{BTreeMap,BinaryHeap},sync::{Arc,OnceLock}};

pub type SweepError = minimum::Error<Error>;

/// A sweep's least value at a point, the roll time it is least at, and whether a second contact
/// time reads nearly as low (`SweptField::minimum_relative`).
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct SweptMinimum { pub value: f64,pub time: f64,pub tied: bool }

/// The field min_t source(inverse(motion(t)) x) over a finite closed interval.
/// Source, motion and domain are immutable solved snapshots. Its material is
/// closure({f<0}); the field is one-Lipschitz but need not be signed distance.
/// A point domain represents one fixed pose. Source-solve error is separate.
#[derive(Clone,Debug)]
pub struct SweptField {source:SpatialField,motion:Family,domain:I,caches:Arc<SweepCaches>}

/// What a sweep works out once and keeps, shared by every clone: an indexed cut's copies are one
/// sweep placed apart, and each reads the one table at its own point turned into the sweep's frame.
/// Nothing here is ever invalidated — source, motion and domain are an immutable snapshot, and an
/// edit to the model builds a new sweep, and new caches with it.
///
/// (`SweepEvaluator` keeps interval motion bounds at the midpoints of the cells its refiner asks,
/// capped by its caller: interval poses of arbitrary times for enclosures, where these are plain
/// poses at the fixed dyadic times every reading shares. The two are different numbers of different
/// times and are kept apart.)
#[derive(Debug,Default)]
struct SweepCaches {
    /// The inverse poses at the first `ROLL_LEVELS` dyadic divisions of the roll, which every
    /// search reads (`Roll`).
    poses:OnceLock<Vec<Option<crate::motion::Pose>>>,
    /// The box every pose of the source lies in, as plain numbers: a point outside it is outside
    /// the material (`clear_of`).
    support:OnceLock<Option<[[f64;2];3]>>,
    /// The side of the floor table's cubes: a fraction of the source's own size.
    cube:OnceLock<f64>,
    /// Proven lower bounds of the sweep at the centres of cubes a `floor` query has reached, keyed
    /// by cube and coarsening, filled as they are asked for.
    floors:Memo<([i32;3],u32),Arc<Cube>>,
    /// Whether the source reads a segment as such (`SpatialField::chorded`).
    chorded:OnceLock<bool>,
    /// Adaptive distance fields of the sweep, by the resolution asked for (`cached`).
    adfs:Memo<[u64;3],super::adf::Adf>,
}

/// A sweep's partition of its roll at one cube's centre (`SweptField::floor`): the least bound
/// proven over the roll, and each stretch `(bound, start, end)` in dyadic roll indices. At a point
/// a distance d from the centre every bound holds less d, the motion being rigid.
#[derive(Debug)]
struct Cube { low: f64,stretches: Box<[(f64,u64,u64)]> }

/// A stretch of roll between two dyadic indices: a lower bound on the field over it, and the
/// readings at its ends (NaN until made). Ordered lowest bound first in a heap.
#[derive(PartialEq)]
struct Stretch(f64,u64,f64,u64,f64);
impl Eq for Stretch {}
impl PartialOrd for Stretch { fn partial_cmp(&self,o: &Self) -> Option<std::cmp::Ordering> { Some(self.cmp(o)) } }
impl Ord for Stretch { fn cmp(&self,o: &Self) -> std::cmp::Ordering { o.0.total_cmp(&self.0) } }

/// Source evaluations made by every sweep search so far, for a caller measuring the oracle.
pub static SIDE_EVALUATIONS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// The source read along one point's path through the roll: at dyadic indices of a grid
/// `ROLL_DEPTH` levels fine (the first `ROLL_LEVELS` levels' inverse poses from the table every
/// search shares), or at any time. It counts its readings, and adds them to `SIDE_EVALUATIONS`
/// when dropped.
struct Roll<'a> { field: &'a SweptField,p: [f64;3],a: f64,b: f64,
    /// How closely a source that is itself a sweep is read, past what the search is asked to: to a
    /// length, or a share of its own value where that is coarser.
    fine: [f64;2],
    table: &'a [Option<crate::motion::Pose>],evaluations: std::cell::Cell<u64> }

impl Roll<'_> {
    /// The grid's last index, and its time.
    const LAST: u64 = 1 << ROLL_DEPTH;
    fn time(&self,i: u64) -> f64 { self.a+(self.b-self.a)*(i as f64/Self::LAST as f64) }
    /// The roll one grid step covers.
    fn per(&self) -> f64 { (self.b-self.a)/Self::LAST as f64 }
    fn value(&self,pose: Option<crate::motion::Pose>) -> f64 { self.place(pose).0 }
    /// The source's value where the pose puts the point, and that place (none for a pose that
    /// cannot be read).
    fn place(&self,pose: Option<crate::motion::Pose>) -> (f64,Option<[f64;3]>) {
        self.evaluations.set(self.evaluations.get()+1);
        let x = pose.map(|m| m.point(self.p));
        (x.map_or(f64::INFINITY,|x| self.field.source.value_to(x,self.fine)),x)
    }
    fn placed(&self,i: u64) -> (f64,Option<[f64;3]>) {
        let step = ROLL_DEPTH-ROLL_LEVELS;
        let pose = if i & ((1u64 << step)-1) == 0 { self.table[(i >> step) as usize] }
            else { self.field.motion.pose_at(self.time(i)).ok().map(|m| m.inverse()) };
        self.place(pose)
    }
    fn at(&self,i: u64) -> f64 { self.placed(i).0 }
    fn at_time(&self,t: f64) -> f64 { self.value(self.field.motion.pose_at(t).ok().map(|m| m.inverse())) }
    fn evaluations(&self) -> u64 { self.evaluations.get() }
    /// The first-order bound over the stretch `[i0, i1]` read `f0` and `f1` at its ends, the
    /// source moving at most `speed` per unit roll: at least their mean less the speed times half
    /// its width.
    fn bound(&self,speed: f64,i0: u64,f0: f64,i1: u64,f1: f64) -> f64 {
        0.5*(f0+f1)-0.5*speed*self.per()*(i1-i0) as f64
    }
}

impl Drop for Roll<'_> {
    fn drop(&mut self) { SIDE_EVALUATIONS.fetch_add(self.evaluations.get(),std::sync::atomic::Ordering::Relaxed); }
}

/// Readings at dyadic roll indices, each made once: stretches carried from a cube share ends. The
/// latest few are looked through first, since a search asks most after what it has just read, and
/// the rest by index: a proof along a contact the tool holds makes thousands.
struct Reads<'a,'b> { roll: &'a Roll<'b>,made: std::cell::RefCell<Made> }
type Placed = (f64,Option<[f64;3]>);
#[derive(Default)]
struct Made { latest: Vec<(u64,Placed)>,rest: BTreeMap<u64,Placed> }
/// How many readings are looked through before they are put by index.
const LATEST: usize = 64;
impl<'a,'b> Reads<'a,'b> {
    fn new(roll: &'a Roll<'b>) -> Self { Self {roll,made:Default::default()} }
    fn placed(&self,i: u64) -> Placed {
        let mut made = self.made.borrow_mut();
        if let Some(&(_,r)) = made.latest.iter().rev().find(|m| m.0 == i) { return r; }
        if let Some(&r) = made.rest.get(&i) { return r; }
        let r = self.roll.placed(i);
        if made.latest.len() == LATEST { let Made {latest,rest} = &mut *made; rest.extend(latest.drain(..LATEST/2)); }
        made.latest.push((i,r));
        r
    }
    fn at(&self,i: u64) -> f64 { self.placed(i).0 }
    /// A reading already in hand, or made now where it is not.
    fn or(&self,i: u64,v: f64) -> f64 { if v.is_nan() { self.at(i) } else { v } }
}

/// The stretches `open` still holds, grouped into contiguous runs in roll order, each a basin:
/// its readings, and the bracket about the lowest of them — the readings either side, or a
/// stretch's width past a run's end.
fn basins(mut open: Vec<(u64,f64,u64,f64)>) -> Vec<(Vec<(u64,f64)>,u64,u64)> {
    open.sort_by_key(|s| s.0);
    let mut runs: Vec<Vec<(u64,f64,u64,f64)>> = Vec::new();
    for s in open {
        match runs.last_mut() { Some(r) if r.last().unwrap().2 == s.0 => r.push(s), _ => runs.push(vec![s]) }
    }
    runs.into_iter().map(|run| {
        let mut readings: Vec<(u64,f64)> = run.iter().map(|s| (s.0,s.1)).collect();
        let end = run[run.len()-1];
        readings.push((end.2,end.3));
        let k = (0..readings.len()).min_by(|&x,&y| readings[x].1.total_cmp(&readings[y].1)).unwrap();
        let w = run[0].2-run[0].0;
        let w0 = readings[k.saturating_sub(1)].0.saturating_sub(if k == 0 { w } else { 0 });
        let w1 = (if k+1 < readings.len() { readings[k+1].0 } else { readings[k].0+w }).min(Roll::LAST);
        (readings,w0,w1)
    }).collect()
}

/// Whether a minimum found at `t` in the window `[lo, hi]` lies within `margin` of an edge the roll
/// goes on past (`open_lo`, `open_hi`): then the minimum may be beyond it.
fn at_edge(t: f64,lo: f64,hi: f64,open_lo: bool,open_hi: bool,margin: f64) -> bool {
    (t-lo < margin && open_lo) || (hi-t < margin && open_hi)
}

/// The least of `value` over the roll `[a, b]` near `time`: Brent's search in a narrow window about
/// it, the window moved on and widened (to a sixty-fourth of the roll) each time the least is
/// found at its edge, so a continuation follows its minimum past the window. Without a time the
/// window is about the least of a coarse sampling, a sixty-fourth of the roll wide. A reading,
/// not a bound: a deeper minimum away from the window is not looked for.
pub(super) fn follow(value: &impl Fn(f64) -> f64,a: f64,b: f64,time: Option<f64>,accuracy: f64) -> Least {
    let mut width = if time.is_some_and(f64::is_finite) { (b-a)/1024. } else { (b-a)/64. };
    let mut centre = time.filter(|t| t.is_finite()).map(|t| t.clamp(a,b)).unwrap_or_else(|| (0..=256)
        .map(|k| a+(b-a)*k as f64/256.).min_by(|x,y| value(*x).total_cmp(&value(*y))).unwrap_or(a));
    let mut found = Least {at:centre,value:value(centre)};
    for _ in 0..16 {
        let here = Least {at:centre,value:value(centre)};
        let (lo,hi) = ((centre-0.5*width).max(a),(centre+0.5*width).min(b));
        // Brent to the accuracy asked, read off the parabola through its best points
        found = brent(value,lo,hi,1e-12*(1.+hi.abs()),60,|_,slack| slack <= 0.25*accuracy);
        // a least value at the roll's own end is no parabola's: read the end itself
        for end in [a,b] {
            if end >= lo && end <= hi { let v = value(end); if v < found.value { found = Least {at:end,value:v}; } }
        }
        // No lower than where it was, it is where it was: over a stretch the value is level along (a
        // point the tool stays over) every time is least, and a search that took whichever of them it
        // ended at walked off along the stretch a window at a time (#1401).
        if here.value <= found.value+0.25*accuracy { found = here; break; }
        // At the window's edge, and not the roll's: the minimum lies beyond; follow it.
        let margin = 0.02*width;
        if !at_edge(found.at,lo,hi,lo > a,hi < b,margin) { break; }
        centre = (found.at+if found.at-lo < margin { -0.45*width } else { 0.45*width }).clamp(a,b);
        width = (2.*width).min((b-a)/64.);
    }
    found
}

/// The step a slope over the roll is read by, as a fraction of the roll.
pub(super) const SLOPE: f64 = 1e-6;

/// Whether `value` is level over the roll about `found`, to the accuracy its least is found to: a
/// thirty-second of the roll read at its ends and between, where any contact's parabola has risen.
pub(super) fn level(value: &impl Fn(f64) -> f64,a: f64,b: f64,found: Least,accuracy: f64) -> bool {
    [-64.,-256.,256.,64.].iter().all(|&k| (value((found.at+(b-a)/k).clamp(a,b))-found.value).abs() <= accuracy)
}

/// Where the edge two pieces of a tool meet in generates its sweep, as `edge` finds it.
pub(super) struct EdgeContact {
    /// The roll time, within the roll.
    pub at: f64,
    /// The sweep's value there.
    pub value: f64,
    /// The first piece's share of the two gradients the sweep's is a mix of.
    pub share: f64,
    /// One piece holds the sweep alone: whether it is the first.
    pub alone: Option<bool>,
}

/// The least over the roll, near `time`, of the greater of a tool's two pieces: at an edge that
/// generates the sweep, where one falls and the other rises through it. There the two are equal, and
/// the time is found by Newton on their difference; elsewhere one piece, touching by its own least,
/// holds the sweep alone.
///
/// As a piece's carrier runs on past the piece, the edge's surface runs on a little past the roll's
/// own ends, by the two pieces' slopes there, `alone` saying whose the sweep really is: a point
/// followed along it up to the roll's end must have the surface on both sides of that end, or what
/// is found of it is the pose's own face, turned from it (#1401).
pub(super) fn edge(x: &impl Fn(f64) -> f64,y: &impl Fn(f64) -> f64,a: f64,b: f64,time: Option<f64>,accuracy: f64) -> EdgeContact {
    let found = follow(&|t| x(t).max(y(t)),a,b,time,accuracy);
    let h = SLOPE*(b-a);
    let reach = (b-a)/64.;
    let mut t = found.at;
    for _ in 0..12 {
        let at = t.clamp(a,b);
        let (lo,hi) = ((at-h).max(a),(at+h).min(b));
        let (sx,sy) = ((x(hi)-x(lo))/(hi-lo),(y(hi)-y(lo))/(hi-lo));
        if !(sx*sy < 0.) { break; }
        let (vx,vy) = (x(at)+sx*(t-at),y(at)+sy*(t-at));
        if (vx-vy).abs() <= accuracy {
            // past the end by more than a point on the surface is off it
            let past = (t-at).abs()*(sx.abs()+sy.abs()) > 1e3*accuracy;
            return EdgeContact {at,value:0.5*(vx+vy),share:sy/(sy-sx),alone:past.then_some((sx < 0.) == (t > b))};
        }
        t -= (vx-vy)/(sx-sy);
        if !((t-found.at).abs() <= reach) { break; }
    }
    let first = x(found.at) >= y(found.at);
    EdgeContact {at:found.at,value:found.value,share:if first { 1. } else { 0. },alone:Some(first)}
}

/// How closely a sweep's value is found where another sweep reads it: `Query::at`'s accuracy.
fn accuracy_at(p: [f64;3]) -> f64 { 1e-10*(1.+crate::space::norm(p)) }

/// `SweptField::depth`, as a fraction of the source's diagonal.
const PROVEN: f64 = 1e-5;
/// The cubes a sweep's `floor` table is kept in are the source's diagonal over this.
const FLOOR_CUBES: f64 = 256.;
/// Source evaluations a cube's bound may spend.
const FLOOR_BUDGET: u64 = 64;

/// Dyadic level at which the searches stop splitting and search each basin left (see `side`).
const ROLL_BASIN: u32 = 6;

/// Dyadic levels of the roll whose inverse poses every search shares: 2¹⁰ + 1 of them.
const ROLL_LEVELS: u32 = 10;
/// Dyadic levels a stretch may be split to: its ends are integers on a grid this fine.
const ROLL_DEPTH: u32 = 40;

/// What a roll search is after, and so when it stops (`RollSearch::run`).
#[derive(Clone,Copy)]
enum Goal {
    /// Every bound at least `cap`, or a reading below it or `budget` evaluations spent
    /// (`SweptField::at_least`).
    AtLeast { cap: f64,budget: u64 },
    /// The least bound within `slack` of the least reading, or `budget` spent
    /// (`SweptField::bound_at`).
    Floor { slack: f64,budget: u64 },
    /// The field's sign: a negative reading, or every bound above `-tolerance` (`SweptField::sign`).
    Sign { tolerance: f64 },
    /// The least value, to `accuracy` or `relative` of itself, a basin's minimum found by Brent's
    /// search; two basins' minima within `tie` are two contact times (`SweptField::minimum_hinted`).
    Minimum { accuracy: f64,relative: f64,tie: f64 },
}

/// How a roll search ended.
enum Ended {
    /// Every bound reached what was asked (`AtLeast`: the least of them; `Floor`: the least bound
    /// with the least reading).
    Proven(f64),
    /// A reading fell below what was asked, or the budget ran out first (`AtLeast`).
    Short,
    /// The goal is met: the search's `best` (with `best_t` and `tied`) is the answer.
    Done,
}

/// One point's search over the roll, the one loop every sweep reading runs: stretches of roll kept
/// lowest bound first, each bound the first-order one (`Roll::bound`) — the source is Lipschitz in
/// the roll by the motion's inverse-point speed bound — or, where that settles nothing, the
/// source's over the chord of the point's path (`bound`), the lowest split at its middle until the
/// goal is met. Where a goal reads minima rather than bounds, splitting pauses a basin wide
/// (`ROLL_BASIN`), each basin left is searched by Brent's method about its lowest reading, and
/// with that to prune by the rest is split until proven (#585): a second pass of the tool in one
/// basin is found, however brief. A source read by its ends alone, or a motion with no bound on
/// its acceleration (`bend`), is left at its basins' searches, which can miss one.
struct RollSearch<'r,'f> {
    read: Reads<'r,'f>,
    goal: Goal,
    /// The motion's speed bound at the point: given, or worked out when first needed and infinite
    /// where the motion gives none.
    speed: std::cell::OnceCell<f64>,
    /// The bound on its acceleration, worked out likewise: infinite, too, where the source reads a
    /// segment by its ends (`SpatialField::chorded`), which the speed's bound already does.
    bend: std::cell::OnceCell<f64>,
    /// Whether the least value alone is asked, as another sweep asks its tool (`SweptField::value`),
    /// and not when it is least nor what ties it: then a stretch the tool stays level along is
    /// settled by its chord as it is met, and no basin is searched for its time.
    tool: bool,
    /// Whether the basins have been searched, and what is left is to be proven (`run`).
    probed: bool,
    /// Whether a stretch keeps the bound it came with where that is higher than its own: a stretch
    /// split from another, or carried from a cube. The bound searches that prove a cube's own
    /// bounds do not.
    inherit: bool,
    open: BinaryHeap<Stretch>,
    best: f64,
    best_t: f64,
    tied: bool,
    /// The window a warm start searched already (`minimum_hinted`): stretches inside it are
    /// skipped, and its minimum is a basin of its own.
    window: Option<(u64,u64,Least)>,
}

impl<'r,'f> RollSearch<'r,'f> {
    fn new(roll: &'r Roll<'f>,goal: Goal,speed: Option<f64>,inherit: bool) -> Self {
        let cell = std::cell::OnceCell::new();
        if let Some(s) = speed { let _ = cell.set(s); }
        Self {read:Reads::new(roll),goal,speed:cell,bend:Default::default(),tool:false,probed:false,inherit,open:BinaryHeap::new(),best:f64::INFINITY,best_t:roll.a,
            tied:false,window:None}
    }
    fn roll(&self) -> &'r Roll<'f> { self.read.roll }
    fn speed(&self) -> f64 {
        let roll = self.roll();
        *self.speed.get_or_init(|| roll.field.motion.inverse_point_speed_bound(roll.p,roll.field.domain).unwrap_or(f64::INFINITY))
    }
    fn bend(&self) -> f64 {
        let roll = self.roll();
        *self.bend.get_or_init(|| {
            let field = roll.field;
            if !*field.caches.chorded.get_or_init(|| field.source.chorded()) { return f64::INFINITY; }
            field.motion.inverse_point_acceleration_bound(roll.p,field.domain).unwrap_or(f64::INFINITY)
        })
    }
    /// What a stretch's bound must pass to settle it, for the goal and the best reading in hand.
    fn below(&self) -> f64 {
        // what is left after the basins is proven to a depth, not to the last digit (`depth`)
        let depth = if self.probed { self.roll().field.depth() } else { 0. };
        match self.goal {
            Goal::Sign {tolerance} => -tolerance.max(depth),
            Goal::Minimum {accuracy,relative,..} =>
                self.best-accuracy.max(depth).max(if self.best.is_finite() { relative*self.best.abs() } else { 0. }),
            Goal::AtLeast {cap,..} => cap,
            Goal::Floor {..} => self.best,
        }
    }
    /// A stretch's bound from its readings, or the bound `given` it came with where that is higher;
    /// and where neither settles it, the source's over the chord of the point's path, less what the
    /// path can leave its chord by: an eighth of its acceleration by the width squared.
    fn bound(&self,i0: u64,f0: f64,i1: u64,f1: f64,given: f64) -> f64 {
        let roll = self.roll();
        let b = roll.bound(self.speed(),i0,f0,i1,f1);
        let b = if self.inherit { b.max(given) } else { b };
        // the basins a minimum is read in are the speed's: which times tie, a crease, is theirs to say
        if b > self.below() || matches!(self.goal,Goal::Minimum {..}) && !self.probed && !self.tool { return b; }
        let h = roll.per()*(i1-i0) as f64;
        let off = 0.125*self.bend()*h*h;
        // no bound over the chord is above the lesser end
        if !(f0.min(f1)-off > b) { return b; }
        let (Some(x0),Some(x1)) = (self.read.placed(i0).1,self.read.placed(i1).1) else { return b };
        roll.evaluations.set(roll.evaluations()+1);
        b.max(roll.field.source.along(x0,x1)[0]-off)
    }
    /// A reading made: the best so far, and when the goal tracks it, its time.
    fn note(&mut self,i: u64,f: f64) {
        match self.goal {
            Goal::Minimum {..} => if f < self.best { self.best = f; self.best_t = self.roll().time(i); },
            _ => self.best = self.best.min(f),
        }
    }
    /// Whether a reading settles the search by itself: one inside the material asked the sign.
    fn decided(&self) -> bool { matches!(self.goal,Goal::Sign {..}) && self.best < 0. }
    /// The whole roll, read at its ends.
    fn seed_ends(&mut self,fa: f64,fb: f64) {
        let last = Roll::LAST;
        self.open.push(Stretch(self.bound(0,fa,last,fb,f64::NEG_INFINITY),0,fa,last,fb));
    }
    /// The stretches a cube's bound was proven over, each bound less `d`, the distance from its
    /// centre, and read here when first taken.
    fn seed_cube(&mut self,d: f64,cube: &Cube) {
        for &(bl,i0,i1) in cube.stretches.iter() { self.open.push(Stretch(bl-d,i0,f64::NAN,i1,f64::NAN)); }
    }
    /// A stretch split at its middle: its three readings (ends and middle), made where not in
    /// hand, noted, and its two halves open. The middle's reading.
    fn halve(&mut self,s: Stretch) -> f64 {
        let Stretch(low,i0,f0,i1,f1) = s;
        let (f0,f1) = (self.read.or(i0,f0),self.read.or(i1,f1));
        let im = i0+(i1-i0)/2;
        let fm = self.read.at(im);
        for (i,f) in [(i0,f0),(i1,f1),(im,fm)] { self.note(i,f); }
        let halves = [Stretch(self.bound(i0,f0,im,fm,low),i0,f0,im,fm),Stretch(self.bound(im,fm,i1,f1,low),im,fm,i1,f1)];
        self.open.extend(halves);
        fm
    }
    /// The widest stretch still open (bounded at or below `below`) that is wider than a basin,
    /// taken out of the heap.
    fn widest(&mut self,basin: u64,below: f64) -> Option<Stretch> {
        let k = self.open.iter().enumerate().filter(|(_,s)| s.0 <= below && s.3-s.1 > basin)
            .max_by_key(|(_,s)| s.3-s.1).map(|(k,_)| k)?;
        let mut all = std::mem::take(&mut self.open).into_vec();
        let wide = all.swap_remove(k);
        self.open = all.into();
        Some(wide)
    }
    /// Whether a stretch lies inside the window already searched.
    fn searched(&self,i0: u64,i1: u64) -> bool { self.window.is_some_and(|(w0,w1,_)| i0 >= w0 && i1 <= w1) }

    fn run(&mut self) -> Ended {
        let roll = self.roll();
        let basin = Roll::LAST >> ROLL_BASIN;
        // the stretches inside a window searched already: proven with the rest
        let mut aside: Vec<Stretch> = Vec::new();
        loop {
            // What a stretch must be bounded below to be worth splitting further, for the goals
            // that search basins (the bound searches split to the grid and ask their own test).
            let below = self.below();
            if let Goal::Floor {slack,budget} = self.goal {
                // Peeked, not taken: the partition the bound is proven over keeps it.
                let Some(top) = self.open.peek() else { return Ended::Done };
                let low = top.0.min(self.best);
                if self.best-low <= slack || roll.evaluations() >= budget || top.3-top.1 < 2 { return Ended::Proven(low); }
            }
            let Some(s) = self.open.pop() else { return Ended::Done };
            match self.goal {
                Goal::AtLeast {cap,budget} => {
                    if s.0 >= cap { return Ended::Proven(s.0); }
                    if roll.evaluations() >= budget || s.3-s.1 < 2 { return Ended::Short; }
                    let fm = self.halve(s);
                    if !(fm >= cap) { return Ended::Short; }
                    continue;
                }
                Goal::Floor {..} => { let _ = self.halve(s); continue; }
                Goal::Sign {..} if s.0 > below => {
                    // every stretch left is above zero: a reading says how far, if none was made
                    if !self.best.is_finite() { self.best = self.read.at(s.1).min(self.read.at(s.3)); }
                    return Ended::Done;
                }
                Goal::Minimum {..} if s.0 > below => return Ended::Done,
                Goal::Minimum {..} if !self.probed && self.searched(s.1,s.3) => { aside.push(s); continue; }
                _ => {}
            }
            let Stretch(low,i0,f0,i1,f1) = s;
            // A stretch carried from a cube is read here before it is split.
            if f0.is_nan() || f1.is_nan() {
                let (f0,f1) = (self.read.at(i0),self.read.at(i1));
                self.note(i0,f0);
                self.note(i1,f1);
                if self.decided() { return Ended::Done; }
                self.open.push(Stretch(self.bound(i0,f0,i1,f1,low),i0,f0,i1,f1));
                continue;
            }
            if self.probed {
                // (the grid's last step: nothing between its ends to read)
                if i1-i0 < 2 { continue; }
                let (before,before_t) = (self.best,self.best_t);
                let _ = self.halve(Stretch(low,i0,f0,i1,f1));
                // A contact held along the tool reads one value give or take its rounding, and of
                // many readings one is below the basin's: no pass, and neither the value nor its
                // time is moved by it.
                let pass = match self.goal { Goal::Sign {tolerance} => -tolerance, _ => below };
                if !(self.best < pass) {
                    (self.best,self.best_t) = (before,before_t);
                    continue;
                }
                match self.goal {
                    Goal::Minimum {accuracy,tie,..} => {
                        // a dip no basin's search found
                        let found = minimum_between(roll,roll.time(i0),roll.time(i1),accuracy);
                        if found.value < self.best { self.best = found.value; self.best_t = found.at; }
                        if before-self.best > tie { self.tied = false; }
                    }
                    _ => return Ended::Done,
                }
                continue;
            }
            if i1-i0 <= basin {
                // A basin is searched only once every stretch still open is a basin wide: one
                // carried from a cube may be wider, and its interior is no reading's neighbour.
                if let Some(wide) = self.widest(basin,below) {
                    self.open.push(Stretch(low,i0,f0,i1,f1));
                    let _ = self.halve(wide);
                    if self.decided() { return Ended::Done; }
                    continue;
                }
                self.open.push(Stretch(low,i0,f0,i1,f1));
                self.search_basins(below);
                // with no bound but the speed's, what is left of a basin costs its width to prove,
                // and is left as its search read it
                if self.decided() || self.bend().is_infinite() || !(roll.field.depth() > 0.) { return Ended::Done; }
                self.probed = true;
                self.open.extend(aside.drain(..));
                continue;
            }
            let _ = self.halve(Stretch(low,i0,f0,i1,f1));
            if self.decided() { return Ended::Done; }
        }
    }

    /// The stretches still able to meet the goal (bounded at or below `below`, outside the window
    /// searched), grouped into contiguous runs in roll order — each a basin whose minimum Brent's
    /// search finds about its lowest reading. That is a reading, not a bound: a second dip inside
    /// one run is what the search goes on to prove there is none of, or to find (`run`), the
    /// stretches all still open.
    fn search_basins(&mut self,below: f64) {
        let roll = self.roll();
        let open: Vec<(u64,f64,u64,f64)> = self.open.iter().filter(|s| s.0 <= below && !self.searched(s.1,s.3))
            .map(|s| (s.1,self.read.or(s.1,s.2),s.3,self.read.or(s.3,s.4))).collect();
        match self.goal {
            Goal::Sign {tolerance} => for (readings,w0,w1) in basins(open) {
                if let Some(&(_,v)) = readings.iter().find(|r| r.1 < 0.) { self.best = v; return; }
                let (lo,hi) = (roll.time(w0),roll.time(w1));
                // settled once a reading is inside, or the least the minimum can be is outside
                let found = brent(&|t| roll.at_time(t),lo,hi,1e-6*(hi-lo),60,|v,slack| v < 0. || v-slack > tolerance).value;
                self.best = self.best.min(found);
                if found < 0. { self.best = found; return; }
            },
            Goal::Minimum {accuracy,relative,tie} => {
                // the accuracy the loop pruned by, as coarse as the best reading allows
                let accuracy = accuracy.max(if self.best.is_finite() { relative*self.best.abs() } else { 0. });
                let mut minima: Vec<Least> = basins(open).into_iter()
                    .map(|(_,w0,w1)| minimum_between(roll,roll.time(w0),roll.time(w1),accuracy)).collect();
                // The window's minimum is a basin too. A run's beside it is the same basin carried
                // on past the window's edge (the contact moved further than the window reaches),
                // and the lower of the two is that basin's minimum.
                if let Some((w0,w1,found)) = self.window {
                    let reach = roll.time(w1)-roll.time(w0);
                    let mut basin_min = found;
                    let mut others = Vec::new();
                    for m in minima {
                        if (m.at-found.at).abs() <= reach { if m.value < basin_min.value { basin_min = m; } }
                        else { others.push(m); }
                    }
                    minima = others;
                    minima.push(basin_min);
                }
                minima.sort_by(|x,y| x.value.total_cmp(&y.value));
                if let Some(&Least {at,value}) = minima.first() { if value < self.best { self.best = value; self.best_t = at; } }
                self.tied = minima.len() > 1 && minima[1].value-minima[0].value <= tie;
            }
            Goal::AtLeast {..} | Goal::Floor {..} => unreachable!("the bound searches split to the grid"),
        }
    }
}

/// Source evaluations a sweep may spend proving an operand cannot decide a reading before it is
/// read in full (`SweptField::query`): about what a warm reading's local search costs.
const AT_LEAST_BUDGET: u64 = 16;

/// The minimum in a bracket of the roll, by Brent's search, to `stop` of its value — the accuracy
/// asked, a thousandth of the value itself for a reading far from the boundary — or to 10⁻⁸ of the
/// bracket, where the value is within 10⁻¹⁶ of the bracket's rise, whichever comes first. That is a
/// parabola's rise. A least that is a corner instead — the contact of a tool's edge, one of its faces
/// falling and the other rising through it — is off by its slope times the bracket, so where the value
/// still rises by more than `stop` that near the least it is searched on, to the roll's roundoff (#1401).
fn minimum_between(roll: &Roll,lo: f64,hi: f64,stop: f64) -> Least {
    let value = |t: f64| roll.at_time(t);
    let fine = 1e-15*(1.+hi.abs());
    let near = (1e-8*(hi-lo)).max(fine);
    let settled = std::cell::Cell::new(false);
    let found = brent(&value,lo,hi,near,80,|_,slack| { settled.set(slack <= stop); settled.get() });
    if settled.get() || near <= fine { return found; }
    let (lo,hi) = ((found.at-2.*near).max(lo),(found.at+2.*near).min(hi));
    if value(lo).max(value(hi))-found.value <= stop { return found; }
    let closer = brent(&value,lo,hi,fine,80,|_,slack| slack <= stop);
    if closer.value < found.value { closer } else { found }
}

impl SweptField {
    /// The sweep of `source`, which may itself hold sweeps, `SWEEPS` deep at most (`operand`'s
    /// contact times are that many).
    pub fn new(source: SpatialField,motion: Family,domain: I) -> Self {
        Self {source,motion,domain,caches:Default::default()}
    }
    pub fn domain(&self) -> I { self.domain }

    /// The source read along `p`'s path through the roll (`Roll`).
    fn roll(&self,p: [f64;3],accuracy: f64,relative: f64) -> Roll<'_> {
        let [a,b] = self.domain.bounds();
        let table = self.caches.poses.get_or_init(|| {
            let n = (1u64 << ROLL_DEPTH) as f64;
            (0..=1u64 << ROLL_LEVELS).map(|k| {
                let t = a+(b-a)*((k << (ROLL_DEPTH-ROLL_LEVELS)) as f64/n);
                self.motion.pose_at(t).ok().map(|m| m.inverse())
            }).collect()
        });
        Roll {field:self,p,a,b,fine:[0.1*accuracy,0.1*relative],table,evaluations:std::cell::Cell::new(0)}
    }

    /// Enclose every generating pose of the source's finite material support.
    /// The entire roll domain is passed through interval motion evaluation.
    pub fn support_bounds(&self) -> Result<Option<V>,Error> {
        self.source.support_bounds()?.map(|b| self.motion.bounds(self.domain)?.point(b)).transpose()
    }

    /// A lower bound at least `cap` on the sweep's value at `p`, when the roll search's first-order
    /// bounds, split lowest first until every one is at least `cap`, prove one (`Goal::AtLeast`).
    /// `None` as soon as a reading falls below `cap`, or after `budget` source evaluations: then
    /// the caller needs the minimum itself (`query`).
    fn at_least(&self,p: [f64;3],cap: f64,budget: u64) -> Option<f64> {
        let roll = self.roll(p,1e-3*cap.abs(),0.);
        let (fa,fb) = (roll.at(0),roll.at(Roll::LAST));
        if !(fa.min(fb) >= cap) { return None; }
        if !(roll.b > roll.a) { return Some(fa.min(fb)); }
        let speed = self.motion.inverse_point_speed_bound(p,self.domain).ok()?;
        let mut search = RollSearch::new(&roll,Goal::AtLeast {cap,budget},Some(speed),false);
        search.seed_ends(fa,fb);
        match search.run() { Ended::Proven(low) => Some(low), _ => None }
    }

    /// A lower bound on the sweep at `p` read from a table: the bound proven over the roll at the
    /// centre of the cube `p` is in (`Cube`), less `p`'s distance from that centre — the field is
    /// one-Lipschitz, a minimum over rigid motions of a one-Lipschitz source. The first query in a
    /// cube pays for its bound and every later one, from any indexed copy of the cut, looks it
    /// up. `None` without a finite source to size the cubes by.
    fn floor(&self,p: [f64;3]) -> Option<f64> {
        // the bound alone, read under the lock: no cube handle taken out for a known cube
        let grid = Grid(self.cube_side());
        if !grid.usable() { return None; }
        let key = grid.key(p);
        let low = self.caches.floors.lock().get(&(key,1)).map(|c| c.low);
        match low {
            Some(low) => Some(low-crate::space::distance(p,grid.centre(key))),
            None => self.cube(p).map(|(d,c)| c.low-d),
        }
    }

    /// The cube `p` is in, filled on first asking, and `p`'s distance from its centre.
    fn cube(&self,p: [f64;3]) -> Option<(f64,Arc<Cube>)> { self.cube_of(p,1) }

    /// `floor` from cubes `coarsening` times as wide: a weaker bound, by the farther centre, from
    /// a table with that cube fewer entries — for sorting out which of many placed copies of a
    /// sweep can matter near a point, where most are far and each bound is asked once.
    pub(super) fn coarse_floor(&self,p: [f64;3],coarsening: u32) -> Option<f64> {
        self.cube_of(p,coarsening).map(|(d,c)| c.low-d)
    }

    ///
    /// None for a tool that is itself a sweep: filling a cube is sixty-four searches of it, and the
    /// distance field a mesher reads asks each point once.
    fn cube_of(&self,p: [f64;3],coarsening: u32) -> Option<(f64,Arc<Cube>)> {
        if self.source.sweeps() > 0 { return None; }
        let grid = Grid(self.cube_side()*coarsening as f64);
        if !grid.usable() { return None; }
        let key = grid.key(p);
        let centre = grid.centre(key);
        let d = crate::space::distance(p,centre);
        let known = self.caches.floors.lock().get(&(key,coarsening)).cloned();
        let cube = match known {
            Some(c) => c,
            None => {
                let c = Arc::new(self.bound_at(centre,0.5*grid.0,FLOOR_BUDGET,2.*grid.0));
                self.caches.floors.lock().insert((key,coarsening),c.clone());
                c
            }
        };
        Some((d,cube))
    }

    /// How deep a pass no basin's search found must be to be found by the proof after it: the
    /// source's diagonal times `PROVEN`, or 0 without a finite support, where none is made. A
    /// contact the tool holds by sliding along itself reads flat over its whole length, and is
    /// settled in stretches as wide as the root of this.
    fn depth(&self) -> f64 { self.cube_side()*FLOOR_CUBES*PROVEN }
    /// The side of the floor table's cubes: the source's diagonal over `FLOOR_CUBES`, or 0 without
    /// a finite source.
    pub(super) fn cube_side(&self) -> f64 {
        *self.caches.cube.get_or_init(|| self.source.support_bounds().ok().flatten().map_or(0.,|b| {
            let d: f64 = b.iter().map(|x| { let [lo,hi] = x.bounds(); (hi-lo)*(hi-lo) }).sum();
            d.sqrt()/FLOOR_CUBES
        }))
    }

    /// A proven lower bound on the sweep at `p` and the partition of the roll it was proven over:
    /// the roll search's first-order bounds, lowest stretch split first, stopped when the lowest
    /// bound is within `slack` of the lowest reading or after `budget` source evaluations
    /// (`Goal::Floor`). Contiguous stretches are merged into runs under their least bound, those
    /// bounded `keep` or more above the least apart from those that are not: a run near each
    /// contact, and the rest of the roll in the runs between, which a point in the cube dismisses
    /// without reading. Always a lower bound however soon it stops; minus infinity, over the whole
    /// roll, where the motion gives no speed bound.
    fn bound_at(&self,p: [f64;3],slack: f64,budget: u64,keep: f64) -> Cube {
        let roll = self.roll(p,slack,0.);
        let last = Roll::LAST;
        let whole = |low: f64| Cube {low,stretches:vec![(low,0,last)].into()};
        let (fa,fb) = (roll.at(0),roll.at(last));
        if !(roll.b > roll.a) { return whole(fa.min(fb)); }
        let Ok(speed) = self.motion.inverse_point_speed_bound(p,self.domain) else { return whole(f64::NEG_INFINITY) };
        let mut search = RollSearch::new(&roll,Goal::Floor {slack,budget},Some(speed),false);
        search.best = fa.min(fb);
        search.seed_ends(fa,fb);
        let Ended::Proven(low) = search.run() else { unreachable!("a floor search always has a stretch open") };
        // In roll order, the stretches near the least kept apart and the rest merged.
        let mut stretches = std::mem::take(&mut search.open).into_vec();
        stretches.sort_by_key(|s| s.1);
        let mut kept: Vec<(f64,u64,u64)> = Vec::new();
        for &Stretch(bl,i0,_,i1,_) in &stretches {
            match kept.last_mut() {
                Some(prev) if (prev.0 >= low+keep) == (bl >= low+keep) && prev.2 == i0 => {
                    prev.0 = prev.0.min(bl); prev.2 = i1;
                }
                _ => kept.push((bl,i0,i1)),
            }
        }
        Cube {low,stretches:kept.into()}
    }

    /// The sweep's value and gradient at `p` read from its adaptive distance field (`adf.rs`),
    /// refined to `resolution`: exact at the octree's corners (found to a hundredth of the
    /// tolerance) and interpolated between, refined only where the surface may pass. A reading
    /// for a mesher that accepts the tolerance, never an interval claim; `None` without a finite
    /// source to size the root cells by.
    fn cached(&self,p: [f64;3],resolution: super::adf::Resolution) -> Option<(f64,[f64;3])> {
        let h = self.cube_side();
        if !(h > 0.) || !h.is_finite() || !(resolution.finest > 0.) { return None; }
        // a root cell sixteen of the floor's cubes across: far from the surface a read is one cell
        let root = 16.*h;
        let accuracy = 1e-2*resolution.tolerance;
        let mut adfs = self.caches.adfs.lock();
        let key = memo::bits([resolution.finest,resolution.coarsest,resolution.tolerance]);
        let adf = adfs.entry(key).or_insert_with(|| super::adf::Adf::new(root,resolution));
        // a corner far from the boundary needs its value only to a hundredth of itself
        Some(adf.read(p,&mut |q| self.minimum_relative(q,accuracy,1e-2,0.).value))
    }

    /// How far `p` stands outside the box the whole sweep lies in, when it does: then no pose of
    /// the source reaches it, and the distance is a lower bound on the field there (it is
    /// one-Lipschitz and the material is inside the box), positive, with the field's sign. A cut
    /// indexed round a blank is far from most points asked about, and reading this costs nothing.
    pub(super) fn clear_of(&self,p: [f64;3]) -> Option<f64> {
        let support = (*self.caches.support.get_or_init(|| self.support_bounds().ok().flatten().map(|b| b.map(|x| x.bounds()))))?;
        let d2: f64 = (0..3).map(|k| (support[k][0]-p[k]).max(p[k]-support[k][1]).max(0.).dpowi(2)).sum();
        (d2 > 0.).then(|| d2.sqrt())
    }

    /// A number with the field's sign at a point (`Want::Sign`), in plain floating point, for a
    /// mesher that asks only which side a point is on: never an interval claim, and its magnitude only an
    /// upper bound on the field. The roll search (`Goal::Sign`) splits stretches lowest bound first
    /// until a reading is negative (inside) or every bound is within a ten-billionth of the point's
    /// size of zero (a tie): far from the boundary one bound decides, and near it the work grows as
    /// the logarithm of the distance.
    ///
    /// Near a rolling contact the path runs along the tool, so the source rises slowly away from
    /// its minimum: a long shallow basin that a first-order bound splits stretch by stretch at
    /// every level, and the chord's settles by the stretch's width squared (`RollSearch`).
    ///
    /// With a `resolution`, a point the box and the floor table leave open reads its sign from the
    /// adaptive distance field (`cached`) before any search: a mesher's sign, off the exact field's
    /// only within about the resolution's tolerance of the boundary.
    fn sign(&self,p: [f64;3],cached: Option<super::Resolution>) -> f64 {
        if let Some(d) = self.clear_of(p) { return d; }
        if let Some(resolution) = cached {
            // the floor alone, read under the lock, before the octree is walked
            if let Some(low) = self.floor(p) { if low > 0. { return low; } }
            if let Some((v,_)) = self.cached(p,resolution) { return v; }
        }
        let seed = self.cube(p);
        if let Some((d,c)) = &seed { if c.low-d > 0. { return c.low-d; } }
        // A bound this close to zero leaves the side a tie a mesher's bisection resolves by
        // position; refining it further buys a sign nothing downstream can use.
        let tolerance = 1e-10*(1.+crate::space::norm(p));
        let roll = self.roll(p,tolerance,1e-3);
        let mut search = RollSearch::new(&roll,Goal::Sign {tolerance},None,true);
        match &seed {
            Some((d,c)) => search.seed_cube(*d,c),
            None => {
                let (fa,fb) = (search.read.at(0),search.read.at(Roll::LAST));
                search.best = fa.min(fb);
                if !(roll.b > roll.a) || search.best < 0. { return search.best; }
                search.seed_ends(fa,fb);
            }
        }
        search.run();
        search.best
    }

    /// The field's value at a point and the roll time it is least at, in plain floating point —
    /// `side`'s search carried on until no stretch of roll can read more than `accuracy` below the
    /// best reading (or `relative` of its own size, where that is coarser), where `side` stops at
    /// the first negative one (`Goal::Minimum`). A Newton step from a point far from the boundary
    /// needs its value to a few digits, and the search stops as soon as no stretch can read that
    /// much lower. The value is a reading in plain floating point, not an interval claim. `tied` is set when the minima of
    /// two separate basins are within `tie` of each other: two contact times, which is a crease of
    /// the swept surface.
    fn minimum_relative(&self,p: [f64;3],accuracy: f64,relative: f64,tie: f64) -> SweptMinimum {
        self.minimum_hinted(p,accuracy,relative,tie,None,false)
    }

    /// `minimum_relative` warm-started from `hint`, the contact time at a nearby point: the
    /// basin-wide window about it (2^-`ROLL_BASIN` of the roll) is searched first, and its
    /// minimum is the best reading the bounded search over the whole roll starts from — so every
    /// stretch that cannot beat it is pruned as `side` prunes, the window itself is not searched
    /// again, and a deeper minimum anywhere else is still found. A hint far from the contact
    /// costs the window's search and nothing in correctness.
    ///
    /// `local` trusts the window: its minimum is returned without the search over the whole roll,
    /// unless it lies at the window's edge (the contact moved further than the window reaches),
    /// when the whole roll is searched after all. That is a continuation, not a minimum: a deeper
    /// contact elsewhere is not looked for, and a caller that takes it must check its conclusions
    /// another way (the refinement checks a crossing's bracket by `side`).
    pub(super) fn minimum_hinted(&self,p: [f64;3],accuracy: f64,relative: f64,tie: f64,hint: Option<f64>,local: bool) -> SweptMinimum {
        self.least(p,accuracy,relative,tie,hint,local,false)
    }

    /// `minimum_hinted`; as the tool of another sweep (`tool`), its value alone (`RollSearch::tool`)
    /// and from no table: the other's path meets a new cube at nearly every reading.
    fn least(&self,p: [f64;3],accuracy: f64,relative: f64,tie: f64,hint: Option<f64>,local: bool,tool: bool) -> SweptMinimum {
        let roll = self.roll(p,accuracy,relative);
        let (a,b) = (roll.a,roll.b);
        let last = Roll::LAST;
        let seed = if b > a && !tool { self.cube(p) } else { None };
        let goal = Goal::Minimum {accuracy,relative,tie};
        let mut search = RollSearch::new(&roll,goal,None,true);
        search.tool = tool;
        let (fa,fb) = if seed.is_some() { (f64::INFINITY,f64::INFINITY) } else { (search.read.at(0),search.read.at(last)) };
        (search.best,search.best_t) = if fa <= fb { (fa,a) } else { (fb,b) };
        let done = |s: &RollSearch| SweptMinimum {value:s.best,time:s.best_t,tied:s.tied};
        if !(b > a) { return done(&search); }
        let basin = last >> ROLL_BASIN;
        // The hint's window, in grid indices, searched first.
        if let Some(t) = hint.filter(|t| t.is_finite() && *t >= a && *t <= b) {
            let centre = ((t-a)/(b-a)*last as f64).round().clamp(0.,last as f64) as u64;
            let (w0,w1) = (centre.saturating_sub(basin/2),(centre+basin/2).min(last));
            let found = minimum_between(&roll,roll.time(w0),roll.time(w1),accuracy);
            if found.value < search.best { (search.best,search.best_t) = (found.value,found.at); }
            search.window = Some((w0,w1,found));
            if local {
                let (lo,hi) = (roll.time(w0),roll.time(w1));
                if !at_edge(found.at,lo,hi,w0 > 0,w1 < last,0.02*(hi-lo)) {
                    return SweptMinimum {value:found.value,time:found.at,tied:false};
                }
            }
        }
        let Ok(speed) = self.motion.inverse_point_speed_bound(p,self.domain) else { return done(&search) };
        let _ = search.speed.set(speed);
        match &seed {
            Some((d,c)) => search.seed_cube(*d,c),
            None => search.seed_ends(fa,fb),
        }
        search.run();
        done(&search)
    }

    /// The sweep's half of a point query (`MaterialField::query`), in the one order every query
    /// takes: the box the whole sweep lies in and the floor table, which settle most points for
    /// nothing; then, asked for them, the adaptive distance field's values (`Source::Cached`); then
    /// the search over the roll. A sign stops at the first of these that settles it. A reading at
    /// `cap` or more is left a bound (`Reading::bound`) — a Boolean asks each operand only below
    /// what already decides it — proven by the box, the floor or the roll search's first-order
    /// bounds, a few evaluations, where the minimum is a whole search. Otherwise it is the tool's
    /// own reading at the roll time the sweep is least at, turned into the world: its value is the
    /// minimum, and so is its gradient (the envelope theorem). `hint` is the contact time at a
    /// nearby point (`Source::Warm`), left holding this point's; the source's leaves are numbered
    /// from `first`.
    pub(super) fn query(&self,p: [f64;3],q: &Query,cap: f64,hint: &mut Option<f64>,first: usize) -> Reading {
        let cached = match q.source { Source::Cached(resolution) => Some(resolution),_ => None };
        if q.want == Want::Sign { return Reading::bound(self.sign(p,cached)); }
        if cap.is_finite() {
            let low = self.clear_of(p).filter(|&d| d >= cap).or_else(|| self.floor(p).filter(|&f| f >= cap));
            if let Some(low) = low { return Reading::bound(low); }
        }
        if let Some(resolution) = cached {
            if let Some((value,gradient)) = self.cached(p,resolution) { return Reading {gradient,..Reading::bound(value)}; }
        }
        if cap.is_finite() {
            if let Some(low) = self.at_least(p,cap,AT_LEAST_BUDGET) { return Reading::bound(low); }
        }
        let local = matches!(q.source,Source::Warm {local:true,..});
        let m = self.minimum_hinted(p,q.accuracy,q.relative,q.tie,*hint,local);
        *hint = Some(m.time);
        // a pose that cannot be read names no operand: the value alone, flagged
        let Some(inverse) = self.motion.pose_at(m.time).ok().map(|x| x.inverse()) else {
            return Reading {ambiguous:true,..Reading::bound(m.value)};
        };
        let r = self.source.reading(inverse.point(p),q,first);
        Reading {value:m.value,gradient:inverse.gradient(r.gradient),operand:r.operand.map(|o| o.swept(m.time)),
            ambiguous:r.ambiguous || m.tied}
    }

    /// The operand a reading at `p` that names `op`, a piece of the tool, is of: the edge it and
    /// another piece meet in where that edge generates the surface (`MaterialField::generator`).
    pub(super) fn generator(&self,p: [f64;3],op: OperandId,accuracy: f64,first: usize) -> Option<OperandId> {
        let (own,time) = ((op.leaf(),op.piece()?),op.time()?);
        if op.and().is_some() { return None; }
        let [a,b] = self.domain.bounds();
        let within = op.within();
        // a tool that is a sweep: an edge of its own tool's may be what generates its surface
        if let Some(edge) = self.motion.pose_at(time).ok()
            .and_then(|m| self.source.generator(m.inverse().point(p),within,accuracy,first)) { return Some(edge.swept(time)); }
        let value = |k: (usize,usize),t: f64| self.motion.pose_at(t).ok().map(|m| m.inverse())
            .and_then(|m| self.source.leaf_value(m.point(p),within.only(k),first)).filter(|v| v.is_finite());
        let h = SLOPE*(b-a);
        // at a roll's own end one piece holds the sweep
        if time-a <= h || b-time <= h { return None; }
        let slope = |k: (usize,usize)| Some((value(k,time+h)?-value(k,time-h)?)/(2.*h));
        let (v,falling) = (value(own,time)?,slope(own)?);
        // level to how closely the contact time was found, a parabola's least being a root
        // of its accuracy wide
        let level = 1e3*accuracy.sqrt();
        if falling.abs() <= level { return None; }
        // from off the surface the contact is the nearest approach, the two pieces apart there by
        // no more than the point is
        let whole = self.motion.pose_at(time).ok().map(|m| self.source.value(m.inverse().point(p)).abs())?;
        let apart = 2.*whole+1e3*accuracy+h*falling.abs();
        let mut best: Option<((usize,usize),f64)> = None;
        for leaf in first..first+self.source.leaf_count() {
            for k in 0..self.source.leaf_pieces(leaf,first) {
                if (leaf,k) == own { continue; }
                let Some(d) = value((leaf,k),time).map(|w| (w-v).abs()) else { continue };
                if d > apart || best.is_some_and(|b| b.1 <= d) { continue; }
                if slope((leaf,k)).is_some_and(|s| s.abs() > level && s*falling < 0.) { best = Some(((leaf,k),d)); }
            }
        }
        best.map(|(other,_)| op.edge(other))
    }

    /// One operand of the tool swept, near its contact time (`MaterialField::operand`).
    pub(super) fn operand(&self,p: [f64;3],op: OperandId,q: &Query,first: usize) -> Option<Reading> {
        let (within,own) = (op.within(),op.leaf());
        let [a,b] = self.domain.bounds();
        let pose = |t: f64| self.motion.pose_at(t).ok().map(|m| m.inverse());
        let whole = op.piece().is_none();
        // A leaf's whole value inside a sweep is the tool's: the tool may be a Boolean, and
        // a leaf of it cuts only where the rest of the tool lets it. Its reading says
        // which leaf decides.
        let read = |x: [f64;3]| if whole { Some(self.source.reading(x,q,first)) }
            else { self.source.leaf_reading(x,q,within,first) };
        // the search reads values alone, the gradient only where it ends
        let value = |t: f64| pose(t).and_then(|m| {
            let x = m.point(p);
            if whole { Some(self.source.value(x)) } else { self.source.leaf_value(x,within,first) }
        }).unwrap_or(f64::INFINITY);
        // One piece's value, of any leaf of the tool, at a roll time.
        let piece = |k: (usize,usize),t: f64| pose(t)
            .and_then(|m| self.source.leaf_value(m.point(p),within.only(k),first)).unwrap_or(f64::INFINITY);
        if let (Some(k),Some(other)) = (op.piece(),op.own_edge()) {
            let own = (own,k);
            let found = edge(&|t| piece(own,t),&|t| piece(other,t),a,b,op.time(),q.accuracy);
            let inverse = pose(found.at)?;
            let read = |k: (usize,usize)| self.source.leaf_reading(inverse.point(p),q,within.only(k),first);
            let (ra,rb) = (read(own)?,read(other)?);
            // held by the two together, its gradient is theirs in the mix the roll is level
            // in (the envelope theorem); held by one alone, it says so
            let w = found.share;
            let gradient = inverse.gradient(std::array::from_fn(|i| w*ra.gradient[i]+(1.-w)*rb.gradient[i]));
            let (oa,ob) = (ra.operand?.swept(found.at),rb.operand?.swept(found.at));
            let operand = match found.alone { None => oa.edge((ob.leaf(),ob.piece()?)),Some(true) => oa,Some(false) => ob };
            return Some(Reading {value:found.value,gradient,operand:Some(operand),ambiguous:false});
        }
        // A time given is a continuation's, near where the least now is: a narrow window
        // about it, widened each time the least is found at its edge.
        let mut found = follow(&value,a,b,op.time(),q.accuracy);
        // A piece the motion carries along itself (a cap turned about its own normal) reads the
        // same at every time, so has no contact of its own: the tool is on it where the whole
        // tool is, about the time given, or, no longer there, wherever in the roll it is
        // (#1401).  Asked only of a point on the piece: off it the time settles nothing.
        if !whole && found.value.abs() <= 1e3*q.accuracy && level(&value,a,b,found,q.accuracy) {
            let tool = |t: f64| pose(t).map_or(f64::INFINITY,|m| self.source.value(m.point(p)));
            let near = follow(&tool,a,b,Some(found.at),q.accuracy);
            found.at = if near.value <= 1e3*q.accuracy { near.at }
                else { self.minimum_hinted(p,q.accuracy,0.,q.tie,None,false).time };
        }
        let inverse = pose(found.at)?;
        let r = read(inverse.point(p))?;
        Some(Reading {gradient:inverse.gradient(r.gradient),operand:r.operand.map(|o| o.swept(found.at)),..r})
    }

    /// `operand`'s value alone.
    pub(super) fn operand_value(&self,p: [f64;3],op: OperandId,first: usize) -> f64 {
        let (within,accuracy) = (op.within(),accuracy_at(p));
        let [a,b] = self.domain.bounds();
        let value = |op: OperandId,t: f64| self.motion.pose_at(t).ok().map(|m| m.inverse())
            .and_then(|m| self.source.leaf_value(m.point(p),op,first)).unwrap_or(f64::INFINITY);
        match (op.piece(),op.own_edge()) {
            (None,_) => self.value(p,[accuracy,0.]),
            (Some(k),Some(other)) => edge(&|t| value(within.only((op.leaf(),k)),t),&|t| value(within.only(other),t),a,b,op.time(),accuracy).value,
            _ => follow(&|t| value(within,t),a,b,op.time(),accuracy).value,
        }
    }

    /// The least of the field at a point as the tool of another sweep reads it: found to a length,
    /// or a share of itself where that is coarser, and no closer than a reading's own.
    pub(super) fn value(&self,p: [f64;3],[accuracy,relative]: [f64;2]) -> f64 {
        self.least(p,accuracy.max(accuracy_at(p)),relative,0.,None,false,true).value
    }

    /// Whether a stretch of its roll is dropped only where the tool is proven not to reach the point
    /// over it, however brief a pass (#585): the tool reads a segment as such and the motion's
    /// acceleration is bounded. Its tool's own sweeps are asked apart.
    pub(crate) fn proven(&self) -> bool {
        self.source.chorded() && self.motion.inverse_point_acceleration_bound([0.;3],self.domain).is_ok_and(f64::is_finite)
    }

    /// How many sweeps deep it is: one, and those of its source.
    pub(super) fn sweeps(&self) -> usize { 1+self.source.sweeps() }

    /// The source, for a reading that follows a minimum to the tool's own gradient.
    pub(crate) fn source(&self) -> &SpatialField { &self.source }

    /// Numerical storage is an evaluator control, not a geometry parameter.
    /// Zero disables caching. Reaching the cap merely recomputes later poses;
    /// it cannot discard motion intervals or change the resulting enclosure.
    pub fn evaluator(&self,max_cached_poses: usize) -> SweepEvaluator {
        SweepEvaluator {field:self.clone(),poses:BTreeMap::new(),max_cached_poses}
    }
}

/// Reusable query state for one immutable swept field. The pose cache belongs
/// to that exact field/motion snapshot and has an explicit capacity.
pub struct SweepEvaluator {
    field:SweptField,
    poses:BTreeMap<u64,MotionBounds>,
    max_cached_poses:usize,
}

impl SweepEvaluator {
    pub fn domain(&self) -> I { self.field.domain }
    pub fn cached_poses(&self) -> usize { self.poses.len() }
    pub fn clear_cache(&mut self) { self.poses.clear(); }

    /// `query` to convergence, unobserved.
    pub fn bounds(&mut self,p: V,options: Options) -> Result<Minimum,SweepError> {
        self.query(p,Stop::Converged,options,None)
    }

    /// Enclose the swept field for every point in the input box, the roll search stopping as
    /// `stop` allows (see `minimum::Stop`): `Converged` to the value tolerance, a field width and
    /// not a geometric export tolerance; `Outside(band)` once the enclosure is strictly outside the
    /// band, which retains bounds and an attained witness and claims no convergence. Termination
    /// status and uncertainty are retained. `observe` sees the raw interval-oracle enclosures, e.g.
    /// to extract independently checkable coverage evidence; it supplies no geometry, bounds or
    /// pruning decisions and cannot change the result.
    pub fn query(&mut self,p: V,stop: Stop,options: Options,mut observe: Option<&mut dyn FnMut(I,I)>)
        -> Result<Minimum,SweepError> {
        // The motion's speed bound over the whole input box.
        let speed = self.field.motion.inverse_point_speed_bound_over(p,self.field.domain)
            .and_then(I::point).map_err(minimum::Error::Oracle)?;
        // The refiner bounds a new cell and then samples the cell's midpoint,
        // and both are the source at the pose of that one midpoint: the last
        // midpoint's value is kept, and only the travel differs.
        let mut last: Option<(u64,I)> = None;
        minimum::refine(self.field.domain,|t| {
            let [lo,hi] = t.bounds(); let mid = lo*0.5+hi*0.5;
            let key = mid.to_bits();
            let value = match last {
                Some((k,value)) if k == key => value,
                _ => {
                    let pose = if let Some(pose) = self.poses.get(&key) { *pose } else {
                        let pose = self.field.motion.bounds(I::point(mid)?)?;
                        if self.poses.len() < self.max_cached_poses { self.poses.insert(key,pose); }
                        pose
                    };
                    let value = self.field.source.bounds_within(pose.inverse_point(p)?,options)?;
                    last = Some((key,value));
                    value
                }
            };
            let dt = t.sub(I::point(mid)?)?.bounds();
            let travel = speed.mul(I::point(dt[0].abs().max(dt[1].abs()))?)?.bounds()[1];
            // SpatialField's constructors establish the one-Lipschitz contract.
            // No arbitrary value callback or assumed evaluation-error band enters.
            let bound = value.add(I::new(-travel,travel)?)?;
            if let Some(o) = observe.as_mut() { o(t,bound); }
            Ok::<_,Error>(bound)
        },options,stop)
    }
}
