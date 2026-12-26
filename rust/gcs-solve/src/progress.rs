//! What a long run is doing, for a front end that wants to say so (#320).
//!
//! A drawing's solids are built, and its claims about them judged, lazily and deep inside a
//! diagnosis, so a front end cannot time them from outside.  The core says when such work begins
//! and ends to whoever listens on this thread (`listen`); with nobody listening, `during` runs the
//! work and names nothing.  The words are the core's (`Work::done`, `Work::running`,
//! `Timings::lines`); the clock is `clock::Instant`, which reads zero where there is none; what to
//! print, and when, is the listener's.  Work that knows how far it has got says so on its gauge
//! (`gauge`), which a listener reads while it runs (`Work::running`).

use std::cell::RefCell;
use std::rc::Rc;
use std::sync::{Arc, Mutex};

use crate::clock::Instant;
use crate::model::Sketch;

/// What kind of work.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Kind {
    /// The document parsed, linked and elaborated into a sketch.
    Elaborate,
    /// The drawing's unknowns solved for.
    Solve,
    /// The diagnosis, everything below it included.
    Diagnose,
    /// A solid's exact B-rep built (`Sketch::exact_solid`).
    Build,
    /// A solid evaluated at an approximation: its boundary, from the B-rep or otherwise
    /// (`Sketch::evaluated_solid`).
    Evaluate,
    /// A solid's stand-in made where its exact B-rep is not (#996): its material field meshed
    /// (`EvaluatedSolid::unbuilt`), within the evaluation that asked.
    Field,
    /// A solid's stand-in made where its exact B-rep is refused: its facet term's boundary.
    Facets,
    /// A claim about solids judged, at every pose it is asked at.
    Claim,
    /// A claim about solids that holds, proved (`diagnose::certified_solids`, #61).
    Prove,
    /// Every pair of an assembly's solids read for shared material (`clear::interference`, #539).
    Interfere,
    /// A drawing followed along a declared parameter (`follow::followed`).
    Follow,
    /// The planes placed from the statements about them, before the drawing is solved (#851).
    Place,
    /// Each drawn instance of a definition held to being a function of what it is given (PT2,
    /// PT3; #851).
    Check,
    /// The diagnosis read through the drawing's parts (D1–D3; #851).
    Parts,
    /// One definition's rows ranked at an instance's inputs (D3; #851): an object, counted once
    /// an instance.
    Rank,
    /// The definitions classified, each read through its first instance (#851).
    Classify,
    /// A load scenario read (#851).
    Scenario,
    /// A statement's blocks over a solid's faces expanded (#994): what they run over and how
    /// many of those faces meet, said before what they make is built.
    Expand,
    /// A front end's whole run of a document (#851): its own time is what no other stage was,
    /// so no time goes unsaid, and while nothing else is open it is what is still going.
    Run,
}

impl Kind {
    /// Whether it is work on the drawing's objects — a solid, a claim about solids or a part's
    /// rows — rather than a stage of the run.
    pub fn is_object(self) -> bool {
        matches!(self, Kind::Build | Kind::Evaluate | Kind::Field | Kind::Facets | Kind::Claim
                       | Kind::Prove | Kind::Rank)
    }
}

/// The statement a piece of work answers to, for a front end to point at.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum At {
    /// The statement that declared solid `i` (`SourceMap::site_of`).
    Solid(usize),
    /// Statement `StmtId(n)`.
    Stmt(u32),
}

/// One piece of work: its kind, what it is about as the source names it, where, and how far it
/// has got.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Work {
    pub kind: Kind,
    pub subject: String,
    pub at: Option<At>,
    pub gauge: Gauge,
}

/// **How far a piece of work has got** (#591), in the core's words (`now at 120deg of (0deg,
/// 360deg)`), set by the work while it runs (`gauge`) and read by a listener, on another thread
/// if it likes: every copy of a work shares one.  What it reads is no part of what the work is,
/// so any two gauges are equal.
#[derive(Clone, Debug, Default)]
pub struct Gauge(Arc<Mutex<Option<String>>>);

impl Gauge {
    /// What it reads, where the work has said.
    pub fn read(&self) -> Option<String> {
        self.0.lock().ok().and_then(|g| g.clone())
    }

    fn set(&self, text: String) {
        if let Ok(mut g) = self.0.lock() {
            *g = Some(text);
        }
    }
}

impl PartialEq for Gauge {
    fn eq(&self, _: &Gauge) -> bool {
        true
    }
}

impl Eq for Gauge {}

impl PartialOrd for Gauge {
    fn partial_cmp(&self, other: &Gauge) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for Gauge {
    fn cmp(&self, _: &Gauge) -> std::cmp::Ordering {
        std::cmp::Ordering::Equal
    }
}

impl Work {
    fn of(kind: Kind, subject: impl Into<String>, at: Option<At>) -> Work {
        Work { kind, subject: subject.into(), at, gauge: Gauge::default() }
    }

    /// Document `name` elaborated.
    pub fn elaborate(name: &str) -> Work {
        Work::of(Kind::Elaborate, name, None)
    }

    /// The solve of `sk`, counted in the unknowns it moves (the diagnosis's params).
    pub fn solve(sk: &Sketch) -> Work {
        let n = sk.free_indices().len();
        Work::of(Kind::Solve, format!("{n} params"), None)
    }

    /// Document `name` diagnosed.
    pub fn diagnose(name: &str) -> Work {
        Work::of(Kind::Diagnose, name, None)
    }

    /// Solid `i`'s exact B-rep built.
    pub fn build(sk: &Sketch, i: usize) -> Work {
        Work::of(Kind::Build, sk.solid_name(i), Some(At::Solid(i)))
    }

    /// Solid `i` evaluated.
    pub fn evaluate(sk: &Sketch, i: usize) -> Work {
        Work::of(Kind::Evaluate, sk.solid_name(i), Some(At::Solid(i)))
    }

    /// **Solid `i`'s stand-in made** (#996): its material field meshed (`Kind::Field`) or its
    /// facet term's boundary read (`Kind::Facets`), where it is not its exact build — `refused` where that is for
    /// a refusal (a round the kernel does not build), so the time is said to be the stand-in's and
    /// why, never the build's: `meshing part from its material field, its exact build refused`.
    pub fn stand_in(sk: &Sketch, i: usize, kind: Kind, refused: bool) -> Work {
        let from = if kind == Kind::Facets { "its facet term" } else { "its material field" };
        let why = if refused { ", its exact build refused" } else { "" };
        Work::of(kind, format!("{} from {from}{why}", sk.solid_name(i)), Some(At::Solid(i)))
    }

    /// A claim judged: `text` is the claim as the report words it (`claim a clear(1mm) b`).
    pub fn claim(text: String, stmt: u32) -> Work {
        Work::of(Kind::Claim, text, Some(At::Stmt(stmt)))
    }

    /// A claim that holds, proved: `text` as `claim`'s.
    pub fn proof(text: String, stmt: u32) -> Work {
        Work::of(Kind::Prove, text, Some(At::Stmt(stmt)))
    }

    /// Every pair of `n` solids read for shared material.
    pub fn interfere(n: usize) -> Work {
        Work::of(Kind::Interfere, format!("{n} solids for interference"), None)
    }

    /// The drawing followed along its declared parameter `name`.
    pub fn follow(name: &str) -> Work {
        Work::of(Kind::Follow, name, None)
    }

    /// A drawing's `n` planes placed before it is solved.
    pub fn place(n: usize) -> Work {
        Work::of(Kind::Place, format!("{n} planes"), None)
    }

    /// `n` drawn instances of definitions checked.
    pub fn check(n: usize) -> Work {
        Work::of(Kind::Check, format!("{n} parts"), None)
    }

    /// The diagnosis read through `n` drawn instances of definitions.
    pub fn parts(n: usize) -> Work {
        Work::of(Kind::Parts, format!("{n} parts"), None)
    }

    /// The rows of an instance of definition `word` ranked at its inputs.
    pub fn rank(word: &str) -> Work {
        Work::of(Kind::Rank, format!("the rows of `{word}`"), None)
    }

    /// `n` definitions classified.
    pub fn classify(n: usize) -> Work {
        Work::of(Kind::Classify, format!("{n} definitions"), None)
    }

    /// Load scenario `name` read.
    pub fn scenario(name: &str) -> Work {
        Work::of(Kind::Scenario, name, None)
    }

    /// Document `name` run, everything in it.
    pub fn run(name: &str) -> Work {
        Work::of(Kind::Run, name, None)
    }

    /// The blocks over a solid's faces under a statement expanded: `subject` is the statement
    /// and what they run over, as the language words it (`flatten`'s tally, #994).
    pub fn expand(subject: String) -> Work {
        Work::of(Kind::Expand, subject, None)
    }

    fn verb(&self) -> (&'static str, &'static str) {
        match self.kind {
            Kind::Elaborate => ("elaborated", "elaborating"),
            Kind::Solve => ("solved for", "solving for"),
            Kind::Diagnose => ("diagnosed", "diagnosing"),
            Kind::Build => ("built", "building"),
            Kind::Evaluate => ("evaluated", "evaluating"),
            Kind::Field => ("meshed", "meshing"),
            Kind::Facets => ("faceted", "faceting"),
            Kind::Claim => ("judged", "judging"),
            Kind::Prove => ("asked a proof of", "asking a proof of"),
            Kind::Interfere => ("checked", "checking"),
            Kind::Follow => ("followed", "following"),
            Kind::Place => ("placed", "placing"),
            Kind::Check => ("checked", "checking"),
            Kind::Parts => ("read the diagnosis through", "reading the diagnosis through"),
            Kind::Rank => ("ranked", "ranking"),
            Kind::Classify => ("classified", "classifying"),
            Kind::Scenario => ("read scenario", "reading scenario"),
            Kind::Run => ("ran", "running"),
            Kind::Expand => ("expanded", "expanding"),
        }
    }

    /// The work as done: `built stator.lamination`.
    pub fn text(&self) -> String {
        format!("{} {}", self.verb().0, self.subject)
    }

    /// The line said when it is done, `total` seconds in all and `own` of them not in work it
    /// started: `built stator.lamination in 2.1 s`, and what it waited on where that was most.
    pub fn done(&self, total: f64, own: f64) -> String {
        if total - own > 0.5 * total && total >= 0.1 {
            format!("{} in {} ({} its own)", self.text(), seconds(total), seconds(own))
        } else {
            format!("{} in {}", self.text(), seconds(total))
        }
    }

    /// The line said while it is still going, `elapsed` seconds in: `still building
    /// stator.copper, 10 s so far`, and how far it has got where its gauge says: `still following
    /// t, now at 120deg of (0deg, 360deg), 3.1 s so far`.
    pub fn running(&self, elapsed: f64) -> String {
        let far = self.gauge.read().map_or(String::new(), |g| format!("{g}, "));
        format!("still {} {}, {far}{} so far", self.verb().1, self.subject, seconds(elapsed))
    }
}

/// A duration as a person reads it: milliseconds below a tenth of a second.
pub fn seconds(s: f64) -> String {
    if s < 0.1 { format!("{:.0} ms", s * 1e3) } else { format!("{s:.1} s") }
}

/// **What a run made that is dear to make again** (#994): told to a listener as it is made, so a
/// test holds a run to making each once — by counting, never by the clock.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Made {
    /// One part of an assembly, counted once per definition, however many placements use it.
    Rebuilt,
    Reused,
    /// The previous elaboration used whole, or a stratum or round used again after an edit.
    ElaborationReused,
    FacesReused,
    RoundReused,
    /// A solid's exact B-rep built (`solid::exact::build`), whoever asked.
    Built,
    /// A solid's exact B-rep another run built of the same recipe, read back (`Incremental::body`).
    BodyReused,
    /// A region of the lowering table built and gated against its field (`lowering::lowered`):
    /// the dear part of a round, a region for each edge and corner of a body rounded all over.
    Lowered,
    /// A solid's own soundness read (`solid::validate`, #534): its face tessellated and held
    /// simple, its roll found — once for a reading held still, however many solids lead to it.
    Validated,
}

/// What an assembly build made and what it used again (#1126). The same events tell a
/// listener each part as it is reached and give the totals at the end of the run.
#[derive(Default)]
pub struct Reuse(std::collections::BTreeMap<Made, usize>);

impl Reuse {
    pub fn record(&mut self, what: Made, subject: &str) -> Option<String> {
        *self.0.entry(what).or_default() += 1;
        match what {
            Made::Reused => Some(format!("reused solid {subject}")),
            Made::Rebuilt => Some(format!("rebuilding solid {subject}")),
            _ => None,
        }
    }

    pub fn summary(&self) -> Option<[String; 2]> {
        let n = |k| self.0.get(&k).copied().unwrap_or(0);
        let (reused, rebuilt) = (n(Made::Reused), n(Made::Rebuilt));
        if reused + rebuilt == 0 { return None }
        let elaboration = if n(Made::ElaborationReused) > 0 {
            "elaboration reused".into()
        } else {
            format!("elaboration rebuilt, reused {} face sets and {} round regions",
                n(Made::FacesReused), n(Made::RoundReused))
        };
        Some([elaboration, format!("assembly solids: {reused} reused, {rebuilt} rebuilt")])
    }
}

/// Whoever is told about work on this thread.  `begin` and `end` nest: every `end` closes the
/// latest `begin` not yet closed.
pub trait Listener {
    fn begin(&self, work: &Work);
    /// `total` seconds from its begin, `own` of them not inside work it started.
    fn end(&self, work: &Work, total: f64, own: f64);
    /// `what` was made of the solid whose key is `subject` (`Made`): heard by a test.
    fn made(&self, _what: Made, _subject: &str) {}
}

/// Tell whoever listens that `what` was made of the solid keyed `subject`: only made when
/// somebody does.
pub fn made(what: Made, subject: impl FnOnce() -> String) {
    if let Some(listener) = LISTENER.with(|l| l.borrow().clone()) {
        listener.made(what, &subject());
    }
}

thread_local! {
    static LISTENER: RefCell<Option<Rc<dyn Listener>>> = const { RefCell::new(None) };
    /// For each piece of work open on this thread, the seconds its own nested work has taken,
    /// and its gauge.
    static OPEN: RefCell<Vec<(f64, Gauge)>> = const { RefCell::new(Vec::new()) };
}

/// Puts back what was listening before, and closes what was left open, however the work it was
/// around ended.
struct Restore(Option<Rc<dyn Listener>>, usize);

impl Drop for Restore {
    fn drop(&mut self) {
        LISTENER.with(|l| *l.borrow_mut() = self.0.take());
        OPEN.with(|o| o.borrow_mut().truncate(self.1));
    }
}

/// Run `work` with `listener` told about what is done on this thread meanwhile.
pub fn listen<T>(listener: Rc<dyn Listener>, work: impl FnOnce() -> T) -> T {
    let before = LISTENER.with(|l| l.borrow_mut().replace(listener));
    let _restore = Restore(before, OPEN.with(|o| o.borrow().len()));
    work()
}

/// Whether anything is listening on this thread.
pub fn listening() -> bool {
    LISTENER.with(|l| l.borrow().is_some())
}

/// Run `work`, said to be `what` to whoever listens.  `what` is only made when somebody does.
pub fn during<T>(what: impl FnOnce() -> Work, work: impl FnOnce() -> T) -> T {
    let Some(listener) = LISTENER.with(|l| l.borrow().clone()) else { return work() };
    let what = what();
    listener.begin(&what);
    OPEN.with(|o| o.borrow_mut().push((0., what.gauge.clone())));
    let clock = Instant::now();
    let result = work();
    let total = clock.elapsed().as_secs_f64();
    let nested = OPEN.with(|o| {
        let mut o = o.borrow_mut();
        let nested = o.pop().map_or(0., |(n, _)| n);
        if let Some(parent) = o.last_mut() { parent.0 += total; }
        nested
    });
    listener.end(&what, total, (total - nested).max(0.));
    result
}

/// Say how far the innermost work open on this thread has got, on its gauge: `text` is only made
/// when somebody listens.
pub fn gauge(text: impl FnOnce() -> String) {
    OPEN.with(|o| {
        if let Some((_, g)) = o.borrow().last() {
            g.set(text());
        }
    });
}

/// Time spent, by piece of work: what a summary at the end of a run reads.  The same work done
/// again (a solid evaluated at each pose of a claim's sweep) is one row, counted.
#[derive(Clone, Debug, Default)]
pub struct Timings {
    rows: std::collections::BTreeMap<Work, Row>,
}

#[derive(Clone, Copy, Debug, Default)]
struct Row {
    count: usize,
    total: f64,
    own: f64,
    /// How many rows there were when it was first done: the order the run first finished each
    /// piece of work, one inside another before it.
    first: usize,
}

impl Timings {
    /// Record one piece of work done: how many times it has been, this one included.
    pub fn add(&mut self, work: &Work, total: f64, own: f64) -> usize {
        let first = self.rows.len();
        let row = self.rows.entry(work.clone()).or_insert(Row { first, ..Row::default() });
        row.count += 1;
        row.total += total;
        row.own += own;
        row.count
    }

    /// The solids, claims and parts' rows, the most time of its own first, at most `most` of
    /// them: each line with the work it is about, for a front end to say where.  `own  total
    /// what (×n)`.
    pub fn lines(&self, most: usize) -> Vec<(String, &Work)> {
        let mut rows: Vec<_> = self.rows.iter()
            .filter(|(w, _)| w.kind.is_object())
            .collect();
        rows.sort_by(|a, b| b.1.own.total_cmp(&a.1.own).then_with(|| a.0.cmp(b.0)));
        rows.into_iter().take(most).map(|(w, r)| (line(w, r), w)).collect()
    }

    /// What `lines` are, said above them.
    pub fn heading(&self) -> String {
        let own: f64 = self.rows.iter().filter(|(w, _)| w.kind.is_object()).map(|(_, r)| r.own).sum();
        format!("solids, claims and parts, slowest first ({} in all): own time, then with the \
            work it waited on", seconds(own))
    }

    /// **Every stage of the run** (#851), in the order it was first done (one inside another, the
    /// planes inside the elaboration, before it), each as `lines` words one: the elaboration and
    /// the planes it placed, the solve, the diagnosis, each march along a parameter, the parts
    /// checked and the diagnosis read through them — so a run that spent its time somewhere says
    /// where, whether or not it built a solid.
    pub fn stages(&self) -> Vec<String> {
        let mut rows: Vec<_> = self.rows.iter().filter(|(w, _)| !w.kind.is_object()).collect();
        rows.sort_by_key(|(_, r)| r.first);
        rows.into_iter().map(|(w, r)| line(w, r)).collect()
    }

    /// What `stages` are, said above them: and how long the run took, the own time of every piece
    /// of work it reported.
    pub fn stages_heading(&self) -> String {
        let own: f64 = self.rows.values().map(|r| r.own).sum();
        format!("stages, in the order run ({} in all): own time, then with the work it waited on",
            seconds(own))
    }
}

/// A row of `Timings` as it is said: `own  total  what (×n)`.
fn line(w: &Work, r: &Row) -> String {
    let times = if r.count > 1 { format!(" (×{})", r.count) } else { String::new() };
    format!("{:>8} {:>8}  {}{times}", seconds(r.own), seconds(r.total), w.text())
}
