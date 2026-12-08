//! Independent work spread over the machine's cores, answered in order: `map(items, f)` is
//! `items.iter().map(f).collect()` whatever the threads did, so a caller's result never depends on
//! how the work was split. WebAssembly has no threads, and there it is that serial map.

/// How many threads `map` uses at most: the machine's parallelism — one on a worker of
/// `indices_with`'s, whose work asked of the cores is done on it, serially: the cores are busy with
/// the work it is a part of already, and threads started for each piece of work within it cost more
/// than they save (#847: a cell's interior points read on every core, inside a read of every cell on
/// every core, spent most of its time starting and stopping threads).
pub fn threads() -> usize {
    #[cfg(target_arch = "wasm32")]
    { 1 }
    #[cfg(not(target_arch = "wasm32"))]
    { if WORKER.with(std::cell::Cell::get) { 1 } else { std::thread::available_parallelism().map_or(1,|n| n.get()) } }
}

#[cfg(not(target_arch = "wasm32"))]
thread_local! {
    /// Whether this thread is one of `indices_with`'s workers.
    static WORKER: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// `f` of every item, in the items' order, the items taken one at a time by as many threads as
/// there are cores (or items).
pub fn map<T: Sync,R: Send>(items: &[T],f: impl Fn(&T) -> R + Sync) -> Vec<R> {
    indices(items.len(),|i| f(&items[i]))
}

/// **`map`, its work charged as one item after another charges it**: read on every core, and
/// where the caller's meter is passed among them (`util::meter`) — at whichever item the threads
/// reached first, and so at a point that differs from run to run — the meter put back where it
/// stood and the items read again one after another, so a build refused by its budget is refused
/// at the same point every time. Where the meter is not passed, `map`'s answer.
pub(crate) fn map_in_order<T: Sync,R: Send>(items: &[T],f: impl Fn(&T) -> R + Sync) -> Vec<R> {
    // (one thread reads them one after another already; a stopped meter stops every item alike)
    let Some(m) = super::meter::current().filter(|m| !m.stopped() && threads().min(items.len()) > 1) else { return map(items,f) };
    let mark = m.mark();
    let out = map(items,&f);
    if !m.stopped() { return out }
    m.restore(&mark);
    // each item from no warm start, as `indices_with` reads one thread's
    items.iter().map(|x| super::warm::fresh(|| f(x))).collect()
}

/// `f(0), f(1), …, f(n - 1)`, in that order, spread over the cores as `map` is.
pub fn indices<R: Send>(n: usize,f: impl Fn(usize) -> R + Sync) -> Vec<R> {
    indices_with(n,|| (),|_,i| f(i))
}

/// The same, each thread given its own `state` (made by `init`, once a thread) to work with: a
/// cache, say, whose contents change how fast `f` answers but never what.
pub fn indices_with<S,R: Send>(n: usize,init: impl Fn() -> S + Sync,f: impl Fn(&mut S,usize) -> R + Sync) -> Vec<R> {
    let threads = threads().min(n);
    if threads <= 1 {
        let mut state = init();
        // each item from no warm start, as on many threads (`util::warm`), and the caller's kept
        return (0..n).map(|i| super::warm::fresh(|| f(&mut state,i))).collect()
    }
    #[cfg(target_arch = "wasm32")]
    { unreachable!("one thread on wasm") }
    #[cfg(not(target_arch = "wasm32"))]
    {
        use std::sync::{Mutex,atomic::{AtomicUsize,Ordering}};
        let next = AtomicUsize::new(0);
        let done: Mutex<Vec<(usize,R)>> = Mutex::new(Vec::with_capacity(n));
        // the caller's meter counts its workers' work too (`util::meter`), the recognitions it
        // bypasses are theirs (`util::bypass`), and so is its context (`util::context`)
        let meter = super::meter::current();
        let bypass = super::bypass::current();
        let context = super::context::installed();
        std::thread::scope(|scope| {
            for _ in 0..threads {
                scope.spawn(|| super::context::under(context.clone(),|| super::bypass::under(bypass,|| super::meter::under(meter.as_ref(),|| {
                    WORKER.with(|w| w.set(true));
                    let mut mine = Vec::new();
                    let mut state = init();
                    loop {
                        let i = next.fetch_add(1,Ordering::Relaxed);
                        if i >= n { break; }
                        // each item from no warm start, whichever thread took it (`util::warm`)
                        mine.push((i,super::warm::fresh(|| f(&mut state,i))));
                    }
                    done.lock().unwrap_or_else(|e| e.into_inner()).extend(mine);
                }))));
            }
        });
        let mut done = done.into_inner().unwrap_or_else(|e| e.into_inner());
        done.sort_unstable_by_key(|(i,_)| *i);
        done.into_iter().map(|(_,r)| r).collect()
    }
}

/// `items.sort_unstable()`, the items sorted in runs on every core and the runs merged pairwise, the
/// pairs of a round side by side: the same order, since equal items are indistinguishable to an
/// order that is total (every item's key its whole value, as the callers' packed keys are).
pub fn sort<T: Ord + Copy + Send + Sync>(items: &mut [T]) {
    let threads = threads();
    if threads <= 1 || items.len() < 1 << 16 { items.sort_unstable(); return; }
    #[cfg(target_arch = "wasm32")]
    { unreachable!("one thread on wasm") }
    #[cfg(not(target_arch = "wasm32"))]
    {
        let runs = threads.next_power_of_two().min(64);
        let size = items.len().div_ceil(runs);
        std::thread::scope(|scope| { for run in items.chunks_mut(size) { scope.spawn(move || run.sort_unstable()); } });
        // merge runs of `width` pairwise from `from` into `into`, until one run is left
        let mut buffer = items.to_vec();
        let (mut width,mut into_buffer) = (size,true);
        while width < items.len() {
            let (from,into): (&[T],&mut [T]) = if into_buffer { (&*items,&mut buffer[..]) } else { (&buffer[..],&mut *items) };
            std::thread::scope(|scope| {
                for (k,out) in into.chunks_mut(2*width).enumerate() {
                    let start = k*2*width;
                    let a = &from[start..(start+width).min(from.len())];
                    let b = &from[(start+width).min(from.len())..(start+2*width).min(from.len())];
                    scope.spawn(move || merge(a,b,out));
                }
            });
            width *= 2;
            into_buffer = !into_buffer;
        }
        if !into_buffer { items.copy_from_slice(&buffer); }
    }
}

/// Two sorted runs merged into `out`, which is as long as both.
#[cfg(not(target_arch = "wasm32"))]
fn merge<T: Ord + Copy>(a: &[T],b: &[T],out: &mut [T]) {
    let (mut i,mut j) = (0,0);
    for slot in out.iter_mut() {
        *slot = if j >= b.len() || (i < a.len() && a[i] <= b[j]) { i += 1; a[i-1] } else { j += 1; b[j-1] };
    }
}
