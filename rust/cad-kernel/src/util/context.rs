//! **What a caller sets for the kernel's work, one value passed in** (#1082): what the kernel
//! narrates and to where it writes a failed build (`Say`, `Context::dump`), how a graph is planned
//! (`Mode`), whether a trim meets every pair it boxes, and the counts a caller reads of the work
//! done under it (`Counts`). The library reads no environment: the CLI and the FFI read theirs and
//! make one (`Context::from_vars`, which names the variables and reads them through the lookup it
//! is given), and a caller sets one for the process (`Context::set_default`) or for one piece of
//! work (`Context::run`), which `util::par` hands to every worker it starts, as it hands the meter.
//! With none set the kernel says nothing, plans by its rules and counts into a context of its own.
//!
//! Row alignment and certified continuation are selected from geometry
//! by default. Their overrides allow comparisons with the original paths.
use std::cell::RefCell;
use std::ffi::OsString;
use std::path::{Path,PathBuf};
use std::sync::atomic::{AtomicU64,Ordering};
use std::sync::{Arc,OnceLock};

/// **What the kernel narrates**, each on its own: every line said to standard error.
#[derive(Clone,Copy,Debug,PartialEq,Eq,PartialOrd,Ord,Hash)]
pub enum Say {
    /// A Boolean's arrangement, its pieces and their reading, and the traces it takes.
    Booleans = 0,
    /// The time each slow step of a Boolean or a closed sweep took.
    Time = 1,
    /// A closed build's profile (`util::meter::Meter::report`).
    Profile = 2,
    /// A face the mesher could not mesh.
    Mesh = 3,
    /// How each node of a plan was answered.
    Plan = 4,
    /// A swept region's walls and their reading.
    Region = 5,
    /// An upright sweep's faces.
    Upright = 6,
    /// A ring's instants and its fit.
    Ring = 7,
    /// A trim's pairs met, each piece's reading and the result's open edges.
    Trim = 8,
    /// A pose a contact is read at.
    Pose = 9,
    /// A planar envelope's pieces.
    Envelope = 10,
    /// A tube's covers and its seams.
    Tube = 11,
    /// A STEP file checked against its solid.
    Step = 12,
}

impl Say {
    /// Every topic, in order.
    pub const ALL: [Say;13] = [Say::Booleans,Say::Time,Say::Profile,Say::Mesh,Say::Plan,Say::Region,Say::Upright,
        Say::Ring,Say::Trim,Say::Pose,Say::Envelope,Say::Tube,Say::Step];
    /// The environment variable `Context::from_vars` reads the topic from: set, it is said.
    pub fn variable(self) -> &'static str {
        match self {
            Say::Booleans => "SOLVENT_BREP_DEBUG",
            Say::Time => "SOLVENT_BREP_TIME",
            Say::Profile => "SOLVENT_SWEEP_PROFILE",
            Say::Mesh => "SOLVENT_MESH_DEBUG",
            Say::Plan => "SOLVENT_PLAN_SAY",
            Say::Region => "SOLVENT_REGION_DEBUG",
            Say::Upright => "SOLVENT_UPRIGHT_DEBUG",
            Say::Ring => "SOLVENT_RING_DEBUG",
            Say::Trim => "SOLVENT_TRIM_DEBUG",
            Say::Pose => "SOLVENT_POSE_DEBUG",
            Say::Envelope => "SOLVENT_ENVELOPE_DEBUG",
            Say::Tube => "SOLVENT_TUBE_DEBUG",
            Say::Step => "SOLVENT_STEP_DEBUG",
        }
    }
}

/// **How a graph is planned** (`recipe::plan::Mode`, the root's `Mode`).
#[derive(Clone,Copy,Debug,Default,PartialEq,Eq)]
pub enum Mode {
    /// Built from the root under requests, each answered by the first rule that applies.
    #[default]
    Planned,
    /// **The plan with no rule applied**: every node whole, a sweep by the door and then the
    /// Boolean — the oracle a planned build is held to.
    Plain,
}

impl Mode {
    /// The mode this thread's context asks (`Context::planning`).
    pub fn asked() -> Mode { plan() }
}

/// The variable `Context::from_vars` reads the plan's mode from: `plain` for `Mode::Plain`.
pub const PLAN_VARIABLE: &str = "SOLVENT_PLAN";
/// The variable `Context::from_vars` reads the directory a failed build is written to from.
pub const DUMP_VARIABLE: &str = "SOLVENT_SWEEP_DUMP";
/// The variable `Context::from_vars` reads whether a trim meets every pair from: set, it does.
pub const EVERY_PAIR_VARIABLE: &str = "SOLVENT_TRIM_EVERY";

/// **The work done under a context, counted**: by every thread it runs on, its workers' too. A
/// count is read, never acted on.
///
/// Each thread adds to a shard of its own, a cache line apart from the others', and a count read is
/// the sum of the shards: one counter shared by every core, a ring's roots and an integral's reads
/// counted by the million, held them all waiting on its one cache line.
#[derive(Debug,Default)]
pub struct Counts { shards: [Shard;SHARDS] }

/// How many shards `Counts` spreads its threads over.
const SHARDS: usize = 8;

/// One shard of `Counts`: a count of each kind, alone on its cache line.
#[derive(Debug,Default)]
#[repr(align(64))]
struct Shard([AtomicU64;KINDS]);

/// How many kinds `Count` names.
const KINDS: usize = 15;

/// The shard this thread adds to: the threads dealt round them in the order they first count.
fn shard() -> usize {
    static NEXT: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
    thread_local! { static SHARD: usize = NEXT.fetch_add(1,Ordering::Relaxed)%SHARDS; }
    SHARD.with(|s| *s)
}

/// What `Counts` counts, each its own.
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub(crate) enum Count {
    /// Booleans combined (`boolean::combined`).
    Combined = 0,
    /// An integrand's reads (`props`).
    Reads = 1,
    /// A ring's instants read, and the time they took.
    Instants = 2,
    InstantNanos = 3,
    /// A ring's roots sought.
    Roots = 4,
    /// A tube's covers read.
    Covers = 5,
    ContinuationAttempts = 6,
    CertifiedSteps = 7,
    Handoffs = 8,
    LongerTrials = 9,
    LongerSteps = 10,
    ProjectionSteps = 11,
    /// Branches asked for beside a touch along a curve, and the searches for where one crosses it
    /// (`boolean::arriving`).
    Arrivals = 12,
    Crossings = 13,
    /// Bézier patches read to prove a sheet's foot the nearest (`geom::proved`).
    Patches = 14,
}

impl Counts {
    /// `n` more of `c`.
    pub(crate) fn add(&self,c: Count,n: u64) { self.shards[shard()].0[c as usize].fetch_add(n,Ordering::Relaxed); }
    /// How many of `c` so far.
    pub(crate) fn get(&self,c: Count) -> u64 { self.shards.iter().fold(0,|t,s| t.wrapping_add(s.0[c as usize].load(Ordering::Relaxed))) }
    /// The Booleans combined (`boolean::combined`, each time it is asked).
    pub fn combined(&self) -> u64 { self.get(Count::Combined) }
    /// The reads an integral of a face took (`props::area`, `props::volume`).
    pub fn reads(&self) -> u64 { self.get(Count::Reads) }
    /// The instants a ring read, the nanoseconds they took, and the roots it sought.
    pub fn instants(&self) -> [u64;3] { [self.get(Count::Instants),self.get(Count::InstantNanos),self.get(Count::Roots)] }
    /// Local intersection steps attempted, accepted with a certificate,
    /// and accepted with a certified handoff from the preceding step.
    pub fn continuation(&self) -> [u64;3] {
        [Count::ContinuationAttempts,Count::CertifiedSteps,Count::Handoffs].map(|k| self.get(k))
    }
    /// In certified sheet tracing, trials above the nominal length, those
    /// committed and fallback predictor projections (excluding seed and edge searches).
    pub fn continuation_work(&self) -> [u64;3] {
        [Count::LongerTrials,Count::LongerSteps,Count::ProjectionSteps].map(|k| self.get(k))
    }
    /// The covers a tube read.
    pub fn covers(&self) -> u64 { self.get(Count::Covers) }
    /// How often a branch beside a curve two surfaces touch along was followed toward where it crosses
    /// that curve, and how many searches for the crossing that took (#948: one a point, not one a way).
    #[doc(hidden)] pub fn crossings(&self) -> [u64;2] { [self.get(Count::Arrivals),self.get(Count::Crossings)] }
    /// The Bézier patches read to prove the feet of B-spline sheets the nearest.
    #[doc(hidden)] pub fn patches(&self) -> u64 { self.get(Count::Patches) }
}

/// **What a caller sets for the kernel's work** (the module's account).  A clone counts with the one
/// it was cloned from: `Counts` are shared, the rest copied.
#[derive(Clone,Debug,Default)]
pub struct Context {
    said: u32,
    plan: Mode,
    every_pair: bool,
    certify: Option<bool>,
    unaligned: bool,
    dump: Option<Arc<Path>>,
    refused: Option<Watch>,
    counts: Arc<Counts>,
}

/// What a refused operation is handed to (`Context::watching`): the layers below the one that writes
/// it hand it over as itself, for that one to know by its type.
#[derive(Clone)]
struct Watch(Arc<dyn Fn(&dyn std::any::Any)+Send+Sync+std::panic::RefUnwindSafe+std::panic::UnwindSafe>);

impl std::fmt::Debug for Watch {
    fn fmt(&self,f: &mut std::fmt::Formatter) -> std::fmt::Result { f.write_str("Watch") }
}

impl Context {
    /// Nothing said, the plan's rules applied, nothing written, counted afresh.
    pub fn new() -> Context { Context::default() }
    /// **The context the variables ask**, read through `var` (each `Say::variable`, `PLAN_VARIABLE`,
    /// `DUMP_VARIABLE`, `EVERY_PAIR_VARIABLE`): a caller's environment, as the CLI and the FFI read
    /// it with `|k| std::env::var_os(k)`.
    pub fn from_vars(var: impl Fn(&str) -> Option<OsString>) -> Context {
        let mut c = Context::new();
        for s in Say::ALL { if var(s.variable()).is_some() { c = c.saying(s) } }
        if var(PLAN_VARIABLE).is_some_and(|v| v == "plain") { c.plan = Mode::Plain }
        c.every_pair = var(EVERY_PAIR_VARIABLE).is_some();
        c.dump = var(DUMP_VARIABLE).map(|d| Arc::from(PathBuf::from(d)));
        c
    }
    /// `self`, `s` said.
    pub fn saying(mut self,s: Say) -> Context { self.said |= 1 << s as u32; self }
    /// Whether `s` is said.
    pub fn says(&self,s: Say) -> bool { self.said & (1 << s as u32) != 0 }
    /// `self`, its graphs planned in `plan`.
    pub fn planning(mut self,plan: Mode) -> Context { self.plan = plan; self }
    /// How its graphs are planned.
    pub fn plan(&self) -> Mode { self.plan }
    /// Override automatic continuation on large spline sheets. True
    /// requests trials on all sheets, false uses projection only.
    /// Inconclusive steps still use projection and topology checks.
    pub fn certifying_intersections(mut self,enable: bool) -> Context { self.certify = Some(enable); self }
    /// Whether certified intersection steps are permitted.
    pub fn certifies_intersections(&self) -> bool { self.certify != Some(false) }
    /// Permit automatic alignment of spline rows near a tube contact
    /// minimum (default). Disable to reproduce the original tensor fit.
    pub fn aligning_sweep_rows(mut self,enable: bool) -> Context { self.unaligned = !enable; self }
    /// `self`, a trim meeting every pair it boxes (`every`), to tell a fault of the pairing from
    /// one of the assembly.
    pub fn meeting_every_pair(mut self,every: bool) -> Context { self.every_pair = every; self }
    /// Whether a trim meets every pair it boxes.
    pub fn every_pair(&self) -> bool { self.every_pair }
    /// `self`, a failed build's arrangement written to `dir` (`swept::dump`).
    pub fn dumping_to(mut self,dir: impl Into<PathBuf>) -> Context { self.dump = Some(Arc::from(dir.into())); self }
    /// Where a failed build's arrangement is written, if anywhere.
    pub fn dump(&self) -> Option<&Path> { self.dump.as_deref() }
    /// `self`, each operation refused under it handed to `watch`, on the thread that ran it
    /// (`swept::dump::refusals` writes a Boolean's operands).
    pub(crate) fn watching(mut self,watch: impl Fn(&dyn std::any::Any)+Send+Sync+std::panic::RefUnwindSafe+std::panic::UnwindSafe+'static) -> Context {
        self.refused = Some(Watch(Arc::new(watch)));
        self
    }
    /// The work counted under it.
    pub fn counts(&self) -> &Counts { &self.counts }
    /// **`f` under `self`**, on this thread and every worker `util::par` starts inside it, the
    /// context before put back after — however `f` ends, a panic too.
    pub fn run<R>(&self,f: impl FnOnce() -> R) -> R { under(Some(self.clone()),f) }
    /// **`self` the context of every thread that runs under none**, set once for the process (the
    /// CLI's and the FFI's, from their environment); refused, handing `self` back, once set or
    /// once any work has read the default.
    pub fn set_default(self) -> Result<(),Context> { DEFAULT.set(self) }
}

/// The context of a thread that runs under none (`Context::set_default`).
static DEFAULT: OnceLock<Context> = OnceLock::new();

thread_local! {
    /// The context this thread runs under (`Context::run`), none outside every `run`.
    static CURRENT: RefCell<Option<Context>> = const { RefCell::new(None) };
}

fn default() -> &'static Context { DEFAULT.get_or_init(Context::new) }

/// The context this thread runs under.
pub fn current() -> Context { with(Context::clone) }

/// The context a `run` set on this thread, none outside every one: what `util::par` hands on.
pub(crate) fn installed() -> Option<Context> { CURRENT.with(|c| c.borrow().clone()) }

/// `f` run under exactly `context` on this thread (none: the default), the one before put back
/// after — however `f` ends, a panic too.
pub(crate) fn under<R>(context: Option<Context>,f: impl FnOnce() -> R) -> R {
    struct Restore(Option<Context>);
    impl Drop for Restore { fn drop(&mut self) { let c = self.0.take(); CURRENT.with(|x| *x.borrow_mut() = c) } }
    let _restore = Restore(CURRENT.with(|c| c.replace(context)));
    f()
}

/// `f` of the context this thread runs under, read in place.
fn with<R>(f: impl FnOnce(&Context) -> R) -> R {
    CURRENT.with(|c| match &*c.borrow() { Some(x) => f(x),None => f(default()) })
}

/// Whether `s` is said on this thread.
pub(crate) fn says(s: Say) -> bool { with(|x| x.says(s)) }

/// How this thread's graphs are planned.
pub(crate) fn plan() -> Mode { with(|x| x.plan) }

pub(crate) fn continuation_override() -> Option<bool> { with(|c| c.certify) }

pub(crate) fn align_sweep_rows() -> bool { with(|c| !c.unaligned) }

/// `n` more of `c` counted under this thread's context.
pub(crate) fn count(c: Count,n: u64) { with(|x| x.counts.add(c,n)) }

/// An operation refused, `what` it was made only where this thread's context watches for one
/// (`Context::watching`).
pub(crate) fn refused<T: 'static>(what: impl FnOnce() -> T) {
    if let Some(Watch(watch)) = with(|x| x.refused.clone()) { watch(&what()) }
}
