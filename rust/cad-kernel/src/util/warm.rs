//! **Warm starts a thread keeps for its searches**: the last few feet found on each kind of
//! surface whose inverse is a search (a B-spline sheet, a blend, a face family's wall), by the
//! surface's own number (`Own`) — a trace asks of one point after the next a step apart, so the next foot is a
//! Newton step or two from the last. A start changes where a search begins, and so the last bits
//! of what it settles on; so what a thread was asked before must not reach what it answers next
//! where that would make a result depend on anything but its inputs (#735's determinism gate):
//! the starts are forgotten at the start of every parallel item (`util::par`, which deals items to
//! threads as they come free) and of every arrangement (`boolean`), and kept as they were across
//! anything only narration asks (`kept`), so `SOLVENT_BREP_DEBUG` changes no result.
use std::cell::Cell;

/// The kinds of search a start is kept for, each its own few.
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub(crate) enum Kind { Net = 0,Blend = 1,Wall = 2 }

/// How many starts a kind keeps, the newest first.
const KEPT: usize = 4;

/// A kind's starts: each surface's number, its last foot, and the point it is the foot of.
type Starts = [(usize,[f64;2],[f64;3]);KEPT];

const NONE: Starts = [(0,[0.;2],[f64::NAN;3]);KEPT];

thread_local! {
    /// Each kind's starts, a cell a kind, so a search reads and writes only its own.
    static STARTS: [Cell<Starts>;3] = const { [Cell::new(NONE),Cell::new(NONE),Cell::new(NONE)] };
}

/// **A surface's own number**, by which its starts are found: taken the first time it is asked, and
/// no other's ever (a clone takes its own).  By its address they were another's: a surface dropped
/// and one made where it stood, the second read the first's foot of the same point as its own.
pub(crate) type Own = super::kept::Kept<usize>;

/// The number `own` holds.
pub(crate) fn key(own: &Own) -> usize {
    static NEXT: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(1);
    *own.get(|| NEXT.fetch_add(1,std::sync::atomic::Ordering::Relaxed))
}

/// The start kept for the surface numbered `key` of kind `k`, if any.
pub(crate) fn get(k: Kind,key: usize) -> Option<[f64;2]> {
    asked();
    STARTS.with(|s| s[k as usize].get().iter().find(|f| f.0 == key).map(|f| f.1))
}

/// The foot kept for the surface numbered `key` of kind `k` where it is that of `p` itself, bit for bit:
/// the same search asked twice (a side and its gradient, one point read by several conditions).
pub(crate) fn found(k: Kind,key: usize,p: [f64;3]) -> Option<[f64;2]> {
    asked();
    let same = |q: [f64;3]| (0..3).all(|i| q[i].to_bits() == p[i].to_bits());
    STARTS.with(|s| s[k as usize].get().iter().find(|f| f.0 == key).filter(|f| same(f.2)).map(|f| f.1))
}

/// `uv` kept as the start for the surface numbered `key` of kind `k`, the foot of `p`, the oldest of its
/// kind dropped.
pub(crate) fn put(k: Kind,key: usize,uv: [f64;2],p: [f64;3]) {
    asked();
    STARTS.with(|s| {
        let cell = &s[k as usize];
        let mut next = [(key,uv,p);KEPT];
        let mut i = 1;
        for f in cell.get() { if f.0 != key && i < KEPT { next[i] = f; i += 1; } }
        cell.set(next);
    })
}

thread_local! {
    /// The bits of the angles `sines` was last asked, and what it answered.
    static SINES: Cell<([u64;3],[(f64,f64);3])> = const { Cell::new(([0;3],[(0.,1.);3])) };
}

/// **The sine and cosine of three angles**, the last three's kept: a turning motion is asked its pose
/// at an instant and then its rate there. No start, but the answer itself, found by the angles' bits,
/// so nothing depends on whether it was kept.
pub(crate) fn sines(angles: [f64;3]) -> [(f64,f64);3] {
    let key = angles.map(f64::to_bits);
    let last = SINES.get();
    if last.0 == key { return last.1 }
    let found = angles.map(super::fmath::sin_cos);
    SINES.set((key,found));
    found
}

thread_local! {
    /// How many times a start has been asked for or kept, or work charged to a build.
    static ASKED: Cell<u64> = const { Cell::new(0) };
}

/// A start is asked for or kept, or work charged to a build's budget (`meter::charge`): what is being
/// read is to be read again when it is asked again.
#[inline]
pub(crate) fn asked() { ASKED.set(ASKED.get().wrapping_add(1)) }

/// How many answers a table keeps (`Answers`).
const ANSWERS: usize = 1 << 12;

/// **Answers found again by the bits of what was asked** (`traced`, `beside`): `N` numbers by `K`, each in the one
/// place its question falls to, the last to fall there kept.
struct Answers<const K: usize,const N: usize>(std::cell::RefCell<Vec<([u64;K],[f64;N])>>);

impl<const K: usize,const N: usize> Answers<K,N> {
    const fn new() -> Self { Answers(std::cell::RefCell::new(Vec::new())) }
    /// The answer to `of`, `read` where it is not kept. **It is no start, but the answer itself, and kept
    /// only where no start was asked for in reading it**: so it is a function of what was asked alone, and
    /// nothing depends on whether it was kept. Nor is one whose reading a build's budget is charged for:
    /// asked again it is charged again, so a build runs out at one place each time. (What is asked is of a thing by its own number, `Own`, which
    /// is never nought, so no empty place answers.)
    fn get(&self,of: [u64;K],read: impl FnOnce() -> [f64;N]) -> [f64;N] {
        let mixed = |h: u64,x: &u64| { let h = (h^x).wrapping_mul(0xff51_afd7_ed55_8ccd); h^(h>>32) };
        let at = (of.iter().fold(0,mixed)%ANSWERS as u64) as usize;
        if let Some((of_it,found)) = self.0.borrow().get(at) { if *of_it == of { return *found } }
        let before = ASKED.get();
        let found = read();
        if ASKED.get() == before {
            let mut kept = self.0.borrow_mut();
            if kept.is_empty() { kept.resize(ANSWERS,([0;K],[0.;N])) }
            kept[at] = (of,found);
        }
        found
    }
}

thread_local! {
    static TRACED: Answers<2,6> = const { Answers::new() };
    static BESIDE: Answers<6,2> = const { Answers::new() };
}

/// A traced curve's point and rate at `t`, or its point alone, by its own number: about half of what a sweep
/// asks of its body's edges it has asked before, and each is some Newton steps on two sheets.
pub(crate) fn traced(own: &Own,rate: bool,t: f64,read: impl FnOnce() -> [f64;6]) -> [f64;6] {
    TRACED.with(|a| a.get([2*key(own) as u64+u64::from(rate),t.to_bits()],read))
}

/// The foot of `p` on a sheet sought from `hint`, by the sheet's own number.
pub(crate) fn beside(own: &Own,p: [f64;3],hint: [f64;2],read: impl FnOnce() -> [f64;2]) -> [f64;2] {
    let [x,y,z] = p.map(f64::to_bits);
    BESIDE.with(|a| a.get([key(own) as u64,x,y,z,hint[0].to_bits(),hint[1].to_bits()],read))
}

/// Every start this thread keeps forgotten.
pub fn forget() { STARTS.with(|s| for c in s { c.set(NONE) }) }

/// **Where the points of a ball can stand square to a sheet, some distance off it**: within each of
/// `held`'s rectangles of its parameters at one place at most, and nowhere else (`geom::proved::ball`).
#[derive(Clone,Debug)]
pub(crate) struct Ball {
    /// The sheet's number, and the bits of the distance off.
    pub of: (usize,u64),
    pub centre: [f64;3],pub radius: f64,
    /// Each rectangle, and a place in it to seek its one place from.
    pub held: Vec<([[f64;2];2],[f64;2])>,
}

/// How many balls a thread keeps, the last used first: a march reads two sheets or three, and comes
/// back to where it was.
const BALLS: usize = 1024;

/// How the balls of one sheet have been proved: the radius to try next, and how many points to let by
/// before it is tried.
#[derive(Clone,Copy,Debug)]
pub(crate) struct Tries { pub of: (usize,u64),pub radius: f64,pub wait: u32 }

thread_local! {
    static PROVED: std::cell::RefCell<(Vec<Ball>,Vec<Tries>)> = const { std::cell::RefCell::new((Vec::new(),Vec::new())) };
}

/// `f` of the balls this thread keeps and of what proving them took. **They are no starts**: what is
/// answered by a ball is what is answered without one, so none is forgotten between two items.
pub(crate) fn balls<R>(f: impl FnOnce(&mut Vec<Ball>,&mut Vec<Tries>) -> R) -> R {
    PROVED.with(|b| {
        let (balls,tries) = &mut *b.borrow_mut();
        let r = f(balls,tries);
        balls.truncate(BALLS);
        tries.truncate(BALLS);
        r
    })
}

/// `f`'s answer, the starts as they were before it once it is done: what narration asks.
pub(crate) fn kept<R>(f: impl FnOnce() -> R) -> R {
    let before = STARTS.with(|s| s.each_ref().map(Cell::get));
    let r = f();
    STARTS.with(|s| for (c,b) in s.iter().zip(before) { c.set(b) });
    r
}

/// `f`'s answer from no start at all, the starts as they were before it once it is done: what a
/// result that must depend on its inputs alone asks (an arrangement, a parallel item), leaving
/// its caller's searches as it found them.
pub fn fresh<R>(f: impl FnOnce() -> R) -> R { kept(|| { forget(); f() }) }
