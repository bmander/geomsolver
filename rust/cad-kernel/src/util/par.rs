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
    { if WORKER.with(std::cell::Cell::get) { 1 } else { cores() } }
}

/// **`f` as on a machine of `n` cores**: what a test asks to show an answer is the same on any
/// (`threads` and `cores` say `n` on this thread and on the workers sharing its maps; no more
/// threads run than the machine has). On wasm, where there is one, `f`.
#[doc(hidden)]
pub fn as_if<R>(n: usize,f: impl FnOnce() -> R) -> R {
    #[cfg(target_arch = "wasm32")]
    { let _ = n; f() }
    #[cfg(not(target_arch = "wasm32"))]
    { let _told = Told(TOLD.with(|t| t.replace(n))); f() }
}

/// The count of cores told (`as_if`), put back as it was when dropped, however `f` ends.
#[cfg(not(target_arch = "wasm32"))]
struct Told(usize);

#[cfg(not(target_arch = "wasm32"))]
impl Drop for Told {
    fn drop(&mut self) { let was = self.0; TOLD.with(|t| t.set(was)); }
}

/// The cores a map may use: the count told (`as_if`), else the machine's.
#[cfg(not(target_arch = "wasm32"))]
pub(crate) fn cores() -> usize {
    match TOLD.with(std::cell::Cell::get) { 0 => machine(),n => n }
}

/// The machine's parallelism, read once: `available_parallelism` reads the process's cgroup files
/// each time it is asked, and `threads` is asked before every map, most of them small.
#[cfg(not(target_arch = "wasm32"))]
fn machine() -> usize {
    static CORES: std::sync::OnceLock<usize> = std::sync::OnceLock::new();
    *CORES.get_or_init(|| std::thread::available_parallelism().map_or(1,|n| n.get()))
}

#[cfg(not(target_arch = "wasm32"))]
thread_local! {
    /// Whether this thread is one of `indices_with`'s workers.
    static WORKER: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// How many cores this thread was told there are (`as_if`), 0 where it was not.
    static TOLD: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// `f` of every item, in the items' order, the items taken one at a time by as many threads as
/// there are cores (or items).
pub fn map<T: Sync,R: Send>(items: &[T],f: impl Fn(&T) -> R + Sync) -> Vec<R> {
    indices(items.len(),|i| f(&items[i]))
}

/// `map` of `many` items or more, and fewer read one after another: a small solid's faces are read
/// sooner than the threads are woken. Each from no warm start either way, so an answer is the same
/// beside however many others it was asked.
pub(crate) fn over<T: Sync,R: Send>(many: usize,items: &[T],f: impl Fn(&T) -> R + Sync) -> Vec<R> {
    if items.len() < many { items.iter().map(|x| super::warm::fresh(|| f(x))).collect() } else { map_in_order(items,f) }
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

/// Whether `f` holds of every item, **each of them asked** whatever the others answer: what is
/// charged to the meter and kept by a cache does not depend on which was read first.
pub(crate) fn all_in_order<T: Sync>(items: &[T],f: impl Fn(&T) -> bool + Sync) -> bool {
    map_in_order(items,f).into_iter().all(|held| held)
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
        let told = TOLD.with(std::cell::Cell::get);
        // what each thread taking part runs, the caller's among them: items taken one at a time
        // until none is left, each read as a worker reads it (`WORKER`: what it asks of the cores
        // read serially), whichever thread runs it
        let body = || super::context::under(context.clone(),|| super::bypass::under(bypass,|| super::meter::under(meter.as_ref(),|| {
            let _worker = pool::Worker::enter();
            let _told = Told(TOLD.with(|t| t.replace(told)));
            let mut mine = Vec::new();
            let mut state = init();
            loop {
                let i = next.fetch_add(1,Ordering::Relaxed);
                if i >= n { break; }
                // each item from no warm start, whichever thread took it (`util::warm`)
                mine.push((i,super::warm::fresh(|| f(&mut state,i))));
            }
            done.lock().unwrap_or_else(|e| e.into_inner()).extend(mine);
        })));
        pool::run(threads - 1,&body);
        let mut done = done.into_inner().unwrap_or_else(|e| e.into_inner());
        done.sort_unstable_by_key(|(i,_)| *i);
        done.into_iter().map(|(_,r)| r).collect()
    }
}

/// **The threads `indices_with` shares its work with, started once** and kept, waiting, between
/// maps: a thread started for every map cost more than most maps' work (a box's STEP file written
/// in a millisecond spent most of it starting and stopping threads), and a build makes hundreds.
/// A map is offered to the pool as a job on its caller's stack; the caller works on it at once,
/// alongside whichever workers come free, and once it is out of items it takes the job back and
/// waits for those that joined, so no worker holds the job past the map's return. A panic in any
/// of them is the map's own, resumed on the caller.
#[cfg(not(target_arch = "wasm32"))]
mod pool {
    use std::collections::VecDeque;
    use std::sync::{Condvar,Mutex,MutexGuard,Once,OnceLock};
    type Panic = Box<dyn std::any::Any + Send>;

    /// A job offered: the body each thread joining it runs, how many more workers may join it, how
    /// many are running it, and the first panic among them. It lives on the caller's stack, and
    /// is read and written only under the pool's lock.
    struct Job {
        body: *const (dyn Fn() + Sync),
        tickets: usize,
        running: usize,
        panic: Option<Panic>,
    }

    /// A job as the queue holds it.
    struct Offered(*mut Job);
    // SAFETY: a job is touched only under the pool's lock, and outlives its place in the queue and
    // every worker running it (`run` waits for them before it returns)
    unsafe impl Send for Offered {}

    struct Pool {
        queue: Mutex<VecDeque<Offered>>,
        /// signalled when a job is offered
        work: Condvar,
        /// signalled when a job's last running worker is done with it
        done: Condvar,
        /// how many workers were started
        workers: usize,
    }

    fn lock(p: &Pool) -> MutexGuard<'_,VecDeque<Offered>> { p.queue.lock().unwrap_or_else(|e| e.into_inner()) }

    fn pool() -> &'static Pool {
        static POOL: OnceLock<Pool> = OnceLock::new();
        static STARTED: Once = Once::new();
        let p = POOL.get_or_init(|| Pool {
            queue: Mutex::new(VecDeque::new()),work: Condvar::new(),done: Condvar::new(),
            workers: super::machine().saturating_sub(1),
        });
        // the first worker starts the others, so the first map waits on one thread's start, not
        // on every one's; a worker that cannot be started is one fewer to share with
        let start = || std::thread::Builder::new().name("cad-kernel-par".into());
        STARTED.call_once(|| if p.workers > 0 {
            let _ = start().spawn(move || {
                for _ in 1..p.workers { let _ = start().spawn(move || work(p)); }
                work(p)
            });
        });
        p
    }

    /// Whether this thread is taking part in a map (`super::WORKER`), until what is returned is
    /// dropped, when it is put back as it was — however the body ends.
    pub(super) struct Worker(bool);

    impl Worker {
        pub(super) fn enter() -> Worker { Worker(super::WORKER.with(|w| w.replace(true))) }
    }

    impl Drop for Worker {
        fn drop(&mut self) { let was = self.0; super::WORKER.with(|w| w.set(was)); }
    }

    /// A worker's life: each job offered joined, run, and left.
    fn work(p: &'static Pool) {
        super::WORKER.with(|w| w.set(true));
        let mut q = lock(p);
        loop {
            let Some(front) = q.front() else { q = p.work.wait(q).unwrap_or_else(|e| e.into_inner()); continue };
            let job = front.0;
            // SAFETY: the job is in the queue, so its caller is still waiting on it; under the lock
            let body = unsafe {
                (*job).tickets -= 1;
                (*job).running += 1;
                if (*job).tickets == 0 { q.pop_front(); }
                (*job).body
            };
            drop(q);
            // SAFETY: the caller waits for this worker before the body goes out of scope
            let ran = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| unsafe { (*body)() }));
            q = lock(p);
            // SAFETY: `running` counts this worker, so the caller is still waiting; under the lock
            unsafe {
                if let Err(e) = ran { (*job).panic.get_or_insert(e); }
                (*job).running -= 1;
                if (*job).running == 0 { p.done.notify_all(); }
            }
        }
    }

    /// `body` run on this thread and on up to `helpers` workers of the pool beside it, as they come
    /// free, returning once every one that joined has finished it.
    pub(super) fn run(helpers: usize,body: &(dyn Fn() + Sync)) {
        let p = pool();
        let helpers = helpers.min(p.workers);
        if helpers == 0 { body(); return }
        // SAFETY: only the lifetime is erased; no worker reads the body once `run` returns
        let body: &'static (dyn Fn() + Sync) = unsafe { std::mem::transmute(body) };
        let mut job = Job {body,tickets:helpers,running:0,panic:None};
        let ptr: *mut Job = &mut job;
        lock(p).push_back(Offered(ptr));
        for _ in 0..helpers { p.work.notify_one(); }
        let mine = std::panic::catch_unwind(std::panic::AssertUnwindSafe(body));
        let mut q = lock(p);
        // taken back where workers have yet to join it: there is nothing left for them
        q.retain(|o| o.0 != ptr);
        // SAFETY: under the lock
        while unsafe { (*ptr).running } > 0 { q = p.done.wait(q).unwrap_or_else(|e| e.into_inner()); }
        drop(q);
        // SAFETY: no worker holds the job now
        let theirs = unsafe { (*ptr).panic.take() };
        if let Err(e) = mine { std::panic::resume_unwind(e) }
        if let Some(e) = theirs { std::panic::resume_unwind(e) }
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
