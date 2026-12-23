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
    STARTS.with(|s| s[k as usize].get().iter().find(|f| f.0 == key).map(|f| f.1))
}

/// The foot kept for the surface numbered `key` of kind `k` where it is that of `p` itself, bit for bit:
/// the same search asked twice (a side and its gradient, one point read by several conditions).
pub(crate) fn found(k: Kind,key: usize,p: [f64;3]) -> Option<[f64;2]> {
    let same = |q: [f64;3]| (0..3).all(|i| q[i].to_bits() == p[i].to_bits());
    STARTS.with(|s| s[k as usize].get().iter().find(|f| f.0 == key).filter(|f| same(f.2)).map(|f| f.1))
}

/// `uv` kept as the start for the surface numbered `key` of kind `k`, the foot of `p`, the oldest of its
/// kind dropped.
pub(crate) fn put(k: Kind,key: usize,uv: [f64;2],p: [f64;3]) {
    STARTS.with(|s| {
        let cell = &s[k as usize];
        let mut next = [(key,uv,p);KEPT];
        let mut i = 1;
        for f in cell.get() { if f.0 != key && i < KEPT { next[i] = f; i += 1; } }
        cell.set(next);
    })
}

/// Every start this thread keeps forgotten.
pub fn forget() { STARTS.with(|s| for c in s { c.set(NONE) }) }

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
