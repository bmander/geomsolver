//! **Interference across an assembly** (#539): every pair of the solids it is given, not one claim
//! at a time.  An assembly of seventy-five parts is 2,775 pairs, and nobody writes 2,775 claims or
//! knows beforehand which pair will collide, so the pairs are found here: those whose boxes meet
//! are measured as `a clear(0) b` is (`measure_pair`), piece against piece, and the rest are apart.
//!
//! **Contact is not interference.**  A bush in its eye, a journal in its shell and a head on its
//! gasket are drawn touching, on purpose, in every assembly there is, and the facets of two
//! cylinders of one radius cross.  A pair the faceting cannot decide is therefore decided by the
//! exact B-reps (`shared`): the kernel's common of the two, which has a volume where they
//! share material and none where they meet in faces.  Only what neither reading decides — an
//! exact build or a common the kernel refuses — is left undecided, and says why.
//!
//! **Over a declared parameter** (#540, `interference_over`): the same check with a copy of the
//! drawing stood at each sample of the parameter, as a claim over it is judged, each pair kept at
//! its worst.  What of it could not be asked — an instant the drawing is not followed to, a solid
//! that does not build there — is said beside it.
//!
//! **One check, a step at a time** (`Checking`): a solid built or a pair measured a step, so a
//! host can say where it stands between them and drop it for a newer drawing.  Both checks are
//! this run to the end, so a pair is measured one way whoever asks.

use crate::fmath::Det;
use super::{measure_pair, Nearest};
use crate::brep::{boolean, geom, props, topo::Brep};
use crate::model::{Running, Sketch, SolidRequirement, Sweep};
use crate::solid::{self, ApproximationPolicy, EvaluatedSolid, Exact};
use std::collections::{BTreeMap, BTreeSet};
use std::rc::Rc;

/// The thickest film two solids share that is contact and not interference, as a part of the
/// larger one's size: what a solve leaves between two faces it was asked to put together.  A third
/// of a micrometre for a part 300 mm long, under any fit a shop states.
pub const CONTACT: f64 = 1e-6;

/// Two of the solids that share material, or that may: `a` before `b`, by index.
#[derive(Clone, Debug)]
pub struct Meeting {
    pub a: usize,
    pub b: usize,
    /// How deep the material they share is (model units): the diameter of the largest ball in it,
    /// or — read off the exact B-reps, where the faceting could not tell — its mean thickness.
    /// For an undecided pair, what the faceting measured, 0 where that was a gap.
    pub depth: f64,
    /// How far `depth` may be off.
    pub within: f64,
    /// The volume of what they share, where the exact B-reps were asked.
    pub volume: Option<f64>,
    /// The faces it is between, and where.
    pub nearest: Option<Nearest>,
    /// Where the drawing claims how deep the two may share material (`clear(-d)`) and whether they
    /// keep to it is not decided: why not.
    pub open: Option<String>,
}

/// What a check of every pair came to.
#[derive(Clone, Debug, Default)]
pub struct Interference {
    /// The solids checked, and those that could not be, each with why.
    pub solids: Vec<usize>,
    pub unbuilt: Vec<(usize, String)>,
    /// How many of the pairs have boxes that meet: those measured.
    pub near: usize,
    /// How many share material no deeper than the drawing claims they may (`pressed`): not listed.
    pub claimed: usize,
    /// The pairs that share material, deepest first.
    pub overlapping: Vec<Meeting>,
    /// The pairs neither the faceting nor the exact B-reps decide, deepest first, each with why.
    pub undecided: Vec<(Meeting, String)>,
}

impl Interference {
    /// How many pairs the solids checked make.
    pub fn pairs(&self) -> usize {
        self.solids.len() * self.solids.len().saturating_sub(1) / 2
    }

    /// Whether every pair was checked and none shares material.
    pub fn clear(&self) -> bool {
        self.overlapping.is_empty() && self.undecided.is_empty() && self.unbuilt.is_empty()
    }
}

/// **Every pair of `solids` that share material**, where the drawing stands.
pub fn interference(sk: &Sketch, solids: &[usize]) -> Interference {
    if !solid::EVALUATES {
        let why = || solid::UNEVALUATED.to_string();
        return Interference {
            unbuilt: solids.iter().map(|&i| (i, why())).collect(), ..Default::default()
        };
    }
    match to_the_end(sk, Checking::new(solids), &mut |_| {}) {
        Checked::Here(found) => found,
        Checked::Over(_) => unreachable!("a check where the drawing stands"),
    }
}

/// `checking` run to its end, said to whoever listens (`progress::during`).
fn to_the_end(sk: &Sketch, mut checking: Checking, first: &mut dyn FnMut(&Worst)) -> Checked {
    let _holding = sk.caches.held.open();
    let count = checking.solids.len();
    crate::progress::during(|| crate::progress::Work::interfere(count), || {
        while !checking.done() {
            crate::progress::gauge(|| checking.progress(sk).doing);
            checking.step(sk);
            if let Some(w) = checking.along.as_mut().and_then(|a| a.fresh.take()) {
                first(&w);
            }
        }
    });
    checking.found()
}

/// What the reading of one pair came to.
#[derive(Clone)]
enum Found {
    Apart,
    /// Sharing material as the drawing claims they may (`pressed::claimed`).
    Claimed,
    Overlap(Meeting),
    Undecided(Meeting, String),
}

/// A pair as a sweep keeps it: where it is worst, and at how many of the samples it is so at all.
#[derive(Clone, Debug)]
pub struct Worst {
    pub meeting: Meeting,
    /// The parameter's value there, in the units a person reads (degrees for an angle).
    pub at: f64,
    /// How many samples the pair shares material at (of an undecided one, is undecided at).
    pub samples: usize,
}

/// A solid that does not build at some of a sweep's samples: which, the first of them, how many,
/// and why there.
#[derive(Clone, Debug)]
pub struct Failing {
    pub solid: usize,
    pub at: f64,
    pub samples: usize,
    pub why: String,
}

/// What a check of every pair came to over a declared parameter: **sampled**, so what it finds is
/// there and what lies between two samples it has not seen.
#[derive(Clone, Debug)]
pub struct Swept {
    pub over: Running,
    /// The solids asked, and how many samples they were asked at.
    pub solids: Vec<usize>,
    pub samples: usize,
    /// The samples the drawing is not followed to, each with why: nothing was checked there.
    pub missed: Vec<(f64, String)>,
    pub unbuilt: Vec<Failing>,
    /// How many of the pairs have boxes that meet at any sample.
    pub near: usize,
    /// How many share material at some sample, and at none deeper than the drawing claims they may.
    pub claimed: usize,
    /// The pairs that share material at any sample, deepest first.
    pub overlapping: Vec<Worst>,
    /// The pairs undecided at some sample and sharing material at none, each with why.
    pub undecided: Vec<(Worst, String)>,
}

impl Swept {
    /// How many pairs the solids make.
    pub fn pairs(&self) -> usize {
        self.solids.len() * self.solids.len().saturating_sub(1) / 2
    }

    /// Whether every pair was checked at every sample and none shares material.
    pub fn clear(&self) -> bool {
        self.overlapping.is_empty() && self.undecided.is_empty() && self.unbuilt.is_empty()
            && self.missed.is_empty()
    }
}

/// **Every pair of `solids` that share material as the declared parameter `over` runs** (#540), at
/// the samples a claim over it is judged at, or why the drawing is not followed along it.  A pair
/// whose two stand to each other as they did at the last sample is not measured again: most of an
/// assembly stands still, and a piston carries its rings with it.  `first` is told of each pair
/// that shares material at the first sample it is found to (#1371), as it is found: a sweep of an
/// assembly is minutes, and one cut short has then said what it had found.
pub fn interference_over(sk: &Sketch, over: &Running, solids: &[usize],
                         first: &mut dyn FnMut(&Worst)) -> Result<Swept, String> {
    match to_the_end(sk, Checking::over(sk, over, solids)?, first) {
        Checked::Over(found) => Ok(found),
        Checked::Here(_) => unreachable!("a check over a parameter"),
    }
}

/// What a check came to: where the drawing stands, or over a declared parameter.
#[derive(Clone, Debug)]
pub enum Checked {
    Here(Interference),
    Over(Swept),
}

/// Where a check stands: `doing` says it (`` pair 5 of 225: `crank` and `block` ``), `fraction`
/// how much of it is done.
#[derive(Clone, Debug, PartialEq)]
pub struct Checkpoint {
    pub doing: String,
    pub fraction: f64,
}

/// How much of a check over a parameter building the solids where the drawing stands is counted
/// as, and of one that measures them there: what is left is the pairs'.
const BUILDING: [f64; 2] = [0.25, 0.5];

/// **A check of every pair of solids, a step at a time** (`step`): a solid built or a pair
/// measured each.  It holds no drawing: each step is handed the one it was made for.
pub struct Checking {
    solids: Vec<usize>,
    /// What the check runs along, if anything.
    along: Option<Along>,
    stage: Stage,
    /// The solids read where the check now stands, by the order given, and those that failed.
    read: Vec<Read>,
    failed: Vec<(usize, String)>,
    here: Interference,
}

/// A check over a parameter: the samples taken of it and what has been found at them.
struct Along {
    over: Running,
    /// The drawing, stood at sample `at` once the solids are built where it is drawn.
    scratch: Sketch,
    at: Option<(usize, f64)>,
    missed: Vec<(f64, String)>,
    /// Each pair as it was last measured: how the two stood to each other, and what was found.
    last: BTreeMap<(usize, usize), (Standing, Found)>,
    overlapping: BTreeMap<(usize, usize), Worst>,
    undecided: BTreeMap<(usize, usize), (Worst, String)>,
    unbuilt: BTreeMap<usize, Failing>,
    claimed: BTreeSet<(usize, usize)>,
    /// The pair the last step was the first to find sharing material, until it is told (#1371).
    fresh: Option<Worst>,
}

/// What a check does next.
enum Stage {
    /// Read this one of the solids.
    Solid(usize),
    /// Measure this one of the pairs whose boxes meet.
    Pair(usize, Vec<(usize, usize)>),
    /// Stand the drawing at this sample.
    Sample(usize),
    Done,
}

impl Stage {
    /// What follows the sample `k`: the next, or past the last, the end.
    fn after(k: usize) -> Stage {
        if k < crate::diagnose::SWEEP_STEPS { Stage::Sample(k + 1) } else { Stage::Done }
    }
}

impl Checking {
    /// Every pair of `solids` where the drawing stands.
    pub fn new(solids: &[usize]) -> Checking {
        Checking {
            solids: solids.to_vec(), along: None, stage: Stage::Solid(0), read: vec![],
            failed: vec![], here: Interference::default(),
        }
    }

    /// Every pair of `solids` as the declared parameter `over` runs, or why the drawing is not
    /// followed along it.
    pub fn over(sk: &Sketch, over: &Running, solids: &[usize]) -> Result<Checking, String> {
        if !solid::EVALUATES {
            return Err(solid::UNEVALUATED.to_string());
        }
        crate::follow::followed(sk, &over.name).as_ref().as_ref().map_err(|e| e.clone())?;
        Ok(Checking {
            along: Some(Along {
                over: over.clone(), scratch: sk.clone(), at: None, missed: vec![],
                last: BTreeMap::new(), overlapping: BTreeMap::new(), undecided: BTreeMap::new(),
                unbuilt: BTreeMap::new(), claimed: BTreeSet::new(), fresh: None,
            }),
            ..Checking::new(solids)
        })
    }

    pub fn done(&self) -> bool {
        matches!(self.stage, Stage::Done)
    }

    /// The next step of `sk`, the drawing the check was made for: whether it is now done.
    pub fn step(&mut self, sk: &Sketch) -> bool {
        self.stage = match std::mem::replace(&mut self.stage, Stage::Done) {
            Stage::Solid(k) => self.solid(sk, k),
            Stage::Pair(k, near) => self.pair(sk, k, near),
            Stage::Sample(k) => self.sample(k),
            Stage::Done => Stage::Done,
        };
        self.done()
    }

    /// Solid `k` of those given read where the drawing stands, or every one of them at a sample,
    /// where most have only moved; after the last, the pairs follow.
    fn solid(&mut self, drawn: &Sketch, k: usize) -> Stage {
        {
            let stood = self.along.as_ref().filter(|a| a.at.is_some()).map(|a| &a.scratch);
            let n = self.solids.len();
            let to = if stood.is_some() { n } else { (k + 1).min(n) };
            let sk = stood.unwrap_or(drawn);
            let _holding = sk.caches.held.open();
            for &i in &self.solids[k..to] {
                match evaluated(sk, i) {
                    Ok(e) => self.read.push((i, e)),
                    Err(why) => self.failed.push((i, why)),
                }
            }
            if to < n {
                return Stage::Solid(to);
            }
        }
        let failed = std::mem::take(&mut self.failed);
        let near = near(&self.read);
        match &mut self.along {
            None => {
                self.here.solids = self.read.iter().map(|&(i, _)| i).collect();
                self.here.unbuilt = failed;
                self.here.near = near.len();
            }
            // built where the drawing is drawn, so each sample moves them (#412): the drawing the
            // samples are stood in is copied again with what was built
            Some(a) if a.at.is_none() => {
                a.scratch = drawn.clone();
                return Stage::Sample(0);
            }
            Some(a) => for (i, why) in failed {
                let (_, t) = a.at.expect("a sample");
                a.unbuilt.entry(i).or_insert(Failing { solid: i, at: t, samples: 0, why })
                    .samples += 1;
            },
        }
        self.pairs_or_next(0, near)
    }

    /// Pair `k` of `near`, or what follows the last of them.
    fn pairs_or_next(&mut self, k: usize, near: Vec<(usize, usize)>) -> Stage {
        if k < near.len() {
            return Stage::Pair(k, near);
        }
        match &self.along {
            Some(Along { at: Some((s, _)), .. }) => Stage::after(*s),
            _ => Stage::Done,
        }
    }

    fn pair(&mut self, sk: &Sketch, k: usize, near: Vec<(usize, usize)>) -> Stage {
        let (x, y) = (&self.read[near[k].0], &self.read[near[k].1]);
        match &mut self.along {
            None => match pair(sk, x, y) {
                Found::Apart => {}
                Found::Claimed => self.here.claimed += 1,
                Found::Overlap(m) => self.here.overlapping.push(m),
                Found::Undecided(m, why) => self.here.undecided.push((m, why)),
            },
            Some(a) => {
                let (_, t) = a.at.expect("a sample");
                let of = (x.0, y.0);
                let stands = Standing::of(&x.1, &y.1);
                let found = match a.last.get(&of) {
                    Some((as_last, found)) if as_last.same(&stands) => found.clone(),
                    _ => pair(&a.scratch, x, y),
                };
                a.last.insert(of, (stands, found.clone()));
                match found {
                    Found::Apart => {}
                    Found::Claimed => { a.claimed.insert(of); }
                    Found::Overlap(m) => {
                        let w = a.overlapping.entry(of)
                            .or_insert_with(|| Worst { meeting: m.clone(), at: t, samples: 0 });
                        worse(w, m, t);
                        if w.samples == 1 {
                            a.fresh = Some(w.clone());
                        }
                    }
                    Found::Undecided(m, why) => {
                        let (w, _) = a.undecided.entry(of).or_insert_with(
                            || (Worst { meeting: m.clone(), at: t, samples: 0 }, why));
                        worse(w, m, t);
                    }
                }
            }
        }
        self.pairs_or_next(k + 1, near)
    }

    /// The drawing stood at sample `k`, its solids to be read there.
    fn sample(&mut self, k: usize) -> Stage {
        use crate::diagnose::SWEEP_STEPS;
        self.read.clear();
        let a = self.along.as_mut().expect("samples are a parameter's");
        let t = Sweep::declared(a.over.clone()).sample(k, SWEEP_STEPS)
            .expect("inclusive nonzero sweep intervals");
        a.at = Some((k, t));
        // in a window that passes the start of a whole turn, the instant it is a turn on from
        let stood = crate::follow::turned(&a.scratch, &a.over.name, t)
            .and_then(|t| crate::follow::stand(&mut a.scratch, &a.over.name, t));
        if let Err(why) = stood {
            a.missed.push((t, why));
            return Stage::after(k);
        }
        Stage::Solid(0)
    }

    /// Where the check stands, and how much of it is done.
    pub fn progress(&self, sk: &Sketch) -> Checkpoint {
        use crate::diagnose::SWEEP_STEPS;
        let part = |k: usize, n: usize| k as f64 / n.max(1) as f64;
        let name = |i: usize| sk.solid_name(i);
        let sample = self.along.as_ref().and_then(|a| a.at.map(|(k, t)| (k, t, a)));
        let (doing, within) = match &self.stage {
            Stage::Solid(k) => (match self.solids.get(*k) {
                Some(_) if sample.is_some() => "moving the solids".into(),
                Some(&i) => format!("building `{}`, solid {} of {}", name(i), k + 1, self.solids.len()),
                None => "no solid to check".into(),
            }, part(*k, self.solids.len())),
            Stage::Pair(k, near) => (format!("pair {} of {}: `{}` and `{}`", k + 1, near.len(),
                name(self.read[near[*k].0].0), name(self.read[near[*k].1].0)), part(*k, near.len())),
            Stage::Sample(k) => (format!("moving to sample {} of {}", k + 1, SWEEP_STEPS + 1), 0.0),
            Stage::Done => return Checkpoint {
                doing: format!("checked {} solids", self.solids.len()), fraction: 1.0 },
        };
        let building = BUILDING[self.along.is_none() as usize];
        let samples = |k: f64| building + (1.0 - building) * (k / (SWEEP_STEPS + 1) as f64);
        match (sample, &self.stage) {
            // the first sample is taken with the solids built and the drawing at none yet
            (_, Stage::Sample(k)) => Checkpoint {
                doing, fraction: samples(*k as f64) },
            (Some((k, t, a)), stage) => {
                // a sample's solids are moved, which is nothing beside its pairs
                let within = if matches!(stage, Stage::Pair(..)) { within } else { 0.0 };
                Checkpoint {
                    doing: format!("{} = {} (sample {} of {}), {doing}", a.over.name,
                        crate::follow::reading(&a.over, t, sk.units), k + 1, SWEEP_STEPS + 1),
                    fraction: samples(k as f64 + within),
                }
            }
            (None, Stage::Pair(..)) => Checkpoint {
                doing, fraction: building + (1.0 - building) * within },
            (None, _) => Checkpoint { doing, fraction: building * within },
        }
    }

    /// What the check has found so far, deepest first: all of it, once it is `done`.
    pub fn found(&self) -> Checked {
        let Some(a) = &self.along else {
            let mut out = self.here.clone();
            out.overlapping.sort_by(|p, q| q.depth.total_cmp(&p.depth));
            out.undecided.sort_by(|p, q| q.0.depth.total_cmp(&p.0.depth));
            return Checked::Here(out);
        };
        let mut out = Swept {
            over: a.over.clone(), solids: self.solids.clone(),
            samples: crate::diagnose::SWEEP_STEPS + 1, missed: a.missed.clone(),
            unbuilt: a.unbuilt.values().cloned().collect(), near: a.last.len(),
            overlapping: a.overlapping.values().cloned().collect(),
            undecided: a.undecided.iter().filter(|(p, _)| !a.overlapping.contains_key(p))
                .map(|(_, w)| w.clone()).collect(),
            claimed: a.claimed.iter().filter(|p| !a.overlapping.contains_key(p)
                && !a.undecided.contains_key(p)).count(),
        };
        out.overlapping.sort_by(|p, q| q.meeting.depth.total_cmp(&p.meeting.depth));
        out.undecided.sort_by(|p, q| q.0.meeting.depth.total_cmp(&p.0.meeting.depth));
        Checked::Over(out)
    }
}

/// One more sample of a pair, `m` at `t`: kept where it is the deepest so far.
fn worse(w: &mut Worst, m: Meeting, t: f64) {
    w.samples += 1;
    // one no claim allows stands before one a claim may allow
    let (shares, did) = (m.open.is_none(), w.meeting.open.is_none());
    if shares && !did || shares == did && m.depth > w.meeting.depth {
        (w.meeting, w.at) = (m, t);
    }
}

/// How two solids stand to each other: whose geometry each is, and the second's placement in the
/// first's coordinates.
struct Standing {
    shapes: [u64; 2],
    turn: [[f64; 3]; 3],
    from: [f64; 3],
    size: f64,
}

impl Standing {
    fn of(a: &EvaluatedSolid, b: &EvaluatedSolid) -> Standing {
        let (p, q) = (a.rotation(), b.rotation());
        Standing {
            shapes: [a.geometry_serial(), b.geometry_serial()],
            turn: std::array::from_fn(|i| std::array::from_fn(
                |j| (0..3).map(|k| p[k][i] * q[k][j]).sum())),
            from: a.to_local(b.origin()).0,
            size: size(a, b),
        }
    }

    /// Whether the two stand as they did, but for the rounding of moving them together: a
    /// thousandth of what contact is allowed.
    fn same(&self, o: &Standing) -> bool {
        let off = CONTACT * 1e-3;
        self.shapes == o.shapes
            && self.turn.iter().flatten().zip(o.turn.iter().flatten())
                .all(|(a, b)| (a - b).abs() <= off)
            && self.from.iter().zip(&o.from).all(|(a, b)| (a - b).abs() <= off * self.size)
    }
}

/// A solid, by index, as it was evaluated.
type Read = (usize, Rc<EvaluatedSolid>);

/// Whether two solids whose boxes meet share material the drawing does not claim they may.
fn pair(sk: &Sketch, p: &Read, q: &Read) -> Found {
    match met(sk, p, q) {
        Found::Apart => Found::Apart,
        found => match (super::pressed::claimed(sk, (p.0, &p.1), (q.0, &q.1)), found) {
            (Some(Ok(true)), _) => Found::Claimed,
            (Some(Err(why)), Found::Overlap(m)) => Found::Overlap(Meeting { open: Some(why), ..m }),
            (_, found) => found,
        },
    }
}

/// Whether two solids whose boxes meet share material.
fn met(sk: &Sketch, (a, ea): &Read, (b, eb): &Read) -> Found {
    let (a, b) = (*a, *b);
    let requirement = SolidRequirement::from_word(crate::constraints::SolidWord::Clear, 0.0)
        .expect("no gap is a gap");
    let measured = measure_pair(&requirement, ea, eb, None, false);
    let (interval, nearest) = match &measured {
        Ok(e) => (e.measurement().interval(), e.nearest().cloned()),
        Err(_) => (None, None),
    };
    let meeting =
        |depth: f64, within: f64, volume| Meeting { a, b, depth, within, volume, nearest, open: None };
    match interval {
        // apart, or touching with nothing between them to be off
        Some(i) if i.lower() >= 0.0 => Found::Apart,
        // or a film the solve leaves between two faces it put together, their facets exact
        Some(i) if i.lower() == i.upper() && -i.lower() <= CONTACT * size(ea, eb) => Found::Apart,
        Some(i) if i.upper() < 0.0 => {
            let (depth, within) = (-i.midpoint(), i.uncertainty());
            // decided, but how deep is mostly the faceting's: read off the exact solids, and
            // left as measured where the kernel refuses them
            let read = if within > depth / 2.0 { shared(sk, a, b) } else { Ok(None) };
            Found::Overlap(match read {
                Ok(Some((film, volume))) => meeting(film, 0.0, Some(volume)),
                _ => meeting(depth, within, None),
            })
        }
        _ => {
            let (depth, within) =
                interval.map_or((0.0, 0.0), |i| ((-i.midpoint()).max(0.0), i.uncertainty()));
            match shared(sk, a, b) {
                Ok(None) => Found::Apart,
                Ok(Some((film, volume))) => Found::Overlap(meeting(film, 0.0, Some(volume))),
                Err(why) => Found::Undecided(meeting(depth, within, None), match measured {
                    Ok(_) => format!("within the faceting, and not decided exactly: {why}"),
                    Err(e) => e,
                }),
            }
        }
    }
}

/// Solid `i` as a claim measures it: from its exact build where the kernel makes one.
fn evaluated(sk: &Sketch, i: usize) -> Result<Rc<EvaluatedSolid>, String> {
    let policy = ApproximationPolicy::from_unit(solid::REPORT_UNIT);
    if !sk.built_solid(i, policy).is_some_and(|r| r.is_ok()) {
        crate::brep::export::supply_exact_of(sk, i);
    }
    sk.evaluated_solid(i, policy)
}

/// The larger of two solids' sizes: the diagonals of their boxes.
pub(super) fn size(a: &EvaluatedSolid, b: &EvaluatedSolid) -> f64 {
    let diagonal = |e: &EvaluatedSolid| {
        let x = e.bounds();
        crate::plane::norm(std::array::from_fn(|k| x.hi[k] - x.lo[k]))
    };
    diagonal(a).max(diagonal(b))
}

/// The pairs whose boxes meet, each grown by how far its facets may stand inside the surface they
/// stand for: in the order given, found by a sweep along `x`.
fn near(read: &[Read]) -> Vec<(usize, usize)> {
    let boxes: Vec<solid::Box3> =
        read.iter().map(|(_, e)| e.world_bounds().grown(e.sagitta())).collect();
    let mut order: Vec<usize> =
        (0..boxes.len()).filter(|&i| !read[i].1.boundary().is_empty()).collect();
    order.sort_by(|&p, &q| boxes[p].lo[0].total_cmp(&boxes[q].lo[0]).then(p.cmp(&q)));
    let mut pairs = Vec::new();
    for (k, &p) in order.iter().enumerate() {
        for &q in order[k + 1..].iter().take_while(|&&q| boxes[q].lo[0] <= boxes[p].hi[0]) {
            if boxes[p].overlaps(&boxes[q]) {
                pairs.push((p.min(q), p.max(q)));
            }
        }
    }
    pairs.sort_unstable();
    pairs
}

/// **What two solids share, by their exact B-reps**: the mean thickness and the volume of the
/// kernel's common of them (model units), or `None` where they share nothing thicker than contact
/// (`CONTACT`).  Refused where either is not built exactly, or the kernel refuses the common.
fn shared(sk: &Sketch, a: usize, b: usize) -> Result<Option<(f64, f64)>, String> {
    Ok(common(sk, a, b)?.map(|c| (c.film / c.a.mm, c.volume / c.a.mm.dpowi(3))))
}

/// Two solids as they are read against each other, `b` moved to stand about `a`'s origin, and what
/// they share: in millimetres, `size` the larger's.
pub(super) struct Shared {
    pub a: Rc<Exact>,
    pub b: Brep,
    pub size: f64,
    pub brep: Brep,
    film: f64,
    volume: f64,
}

/// The kernel's common of two solids, `None` of it where they share nothing thicker than contact.
pub(super) fn common(sk: &Sketch, a: usize, b: usize) -> Result<Option<Shared>, String> {
    let (a, b) = (exact(sk, a)?, exact(sk, b)?);
    // each about its own origin, in millimetres: `b` moved to stand about `a`'s
    let t = std::array::from_fn(|k| (b.origin[k] - a.origin[k]) * a.mm);
    let b = b.brep.moved(&geom::Rigid { t, ..geom::Rigid::identity() });
    let size = a.brep.size().max(b.size());
    Ok(Common::of(&a.brep, &b, size)?
        .map(|Common { brep, film, volume }| Shared { a, b, size, brep, film, volume }))
}

/// What two B-reps share: the common of them, its mean thickness and its volume.
pub(super) struct Common {
    pub brep: Brep,
    film: f64,
    volume: f64,
}

impl Common {
    /// Of `a` and `b`, the larger of size `size`: `None` where it is no thicker than contact.
    pub(super) fn of(a: &Brep, b: &Brep, size: f64) -> Result<Option<Common>, String> {
        let brep = boolean::combined(a, b, boolean::Op::Common, 0.0).map_err(|e| e.to_string())?;
        if brep.faces().is_empty() {
            return Ok(None);
        }
        let (volume, area) = (props::volume(&brep),
            brep.faces().iter().map(|f| props::area(&brep, f)).sum::<f64>());
        // a film's boundary is its two sides, so its thickness is its volume over half its area
        let film = 2.0 * volume / area;
        if !film.is_finite() {
            return Err("what they share could not be measured".into());
        }
        Ok((film > CONTACT * size).then_some(Common { brep, film, volume }))
    }
}

/// Solid `i`'s exact B-rep: the one supplied for a swept body, else the drawing's own build.
fn exact(sk: &Sketch, i: usize) -> Result<Rc<Exact>, String> {
    match sk.supplied_exact_solid(i) {
        Some(x) if sk.is_swept(i) => Ok(x),
        _ => sk.exact_solid(i),
    }
}
