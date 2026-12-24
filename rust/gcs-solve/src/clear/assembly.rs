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

use super::{measure_pair, Nearest};
use crate::brep::{boolean, geom, props};
use crate::model::{Running, Sketch, SolidRequirement, Sweep};
use crate::solid::{self, ApproximationPolicy, EvaluatedSolid, Exact};
use std::collections::BTreeMap;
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
}

/// What a check of every pair came to.
#[derive(Clone, Debug, Default)]
pub struct Interference {
    /// The solids checked, and those that could not be, each with why.
    pub solids: Vec<usize>,
    pub unbuilt: Vec<(usize, String)>,
    /// How many of the pairs have boxes that meet: those measured.
    pub near: usize,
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
    let _holding = sk.caches.held.open();
    crate::progress::during(|| crate::progress::Work::interfere(solids.len()), || check(sk, solids))
}

/// What the reading of one pair came to.
#[derive(Clone)]
enum Found {
    Apart,
    Overlap(Meeting),
    Undecided(Meeting, String),
}

fn check(sk: &Sketch, solids: &[usize]) -> Interference {
    let (read, unbuilt) = read(sk, solids);
    let near = near(&read);
    let mut out = Interference {
        solids: read.iter().map(|&(i, _)| i).collect(), unbuilt, near: near.len(),
        ..Default::default()
    };
    for (k, &(x, y)) in near.iter().enumerate() {
        crate::progress::gauge(|| format!("pair {} of {}", k + 1, near.len()));
        match pair(sk, &read[x], &read[y]) {
            Found::Apart => {}
            Found::Overlap(m) => out.overlapping.push(m),
            Found::Undecided(m, why) => out.undecided.push((m, why)),
        }
    }
    out.overlapping.sort_by(|p, q| q.depth.total_cmp(&p.depth));
    out.undecided.sort_by(|p, q| q.0.depth.total_cmp(&p.0.depth));
    out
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
    if !solid::EVALUATES {
        return Err(solid::UNEVALUATED.to_string());
    }
    crate::follow::followed(sk, &over.name).as_ref().as_ref().map_err(|e| e.clone())?;
    Ok(crate::progress::during(|| crate::progress::Work::interfere(solids.len()),
        || run(sk, over, solids, first)))
}

fn run(sk: &Sketch, over: &Running, solids: &[usize], first: &mut dyn FnMut(&Worst)) -> Swept {
    use crate::diagnose::SWEEP_STEPS;
    // built and evaluated where the drawing stands, so each sample moves them (#412)
    read(sk, solids);
    let mut scratch = sk.clone();
    let sweep = Sweep::declared(over.clone());
    let mut out = Swept {
        over: over.clone(), solids: solids.to_vec(), samples: SWEEP_STEPS + 1, missed: vec![],
        unbuilt: vec![], near: 0, overlapping: vec![], undecided: vec![],
    };
    // each pair as it was last measured: how the two stood to each other, and what was found
    let mut last: BTreeMap<(usize, usize), (Standing, Found)> = BTreeMap::new();
    let mut overlapping: BTreeMap<(usize, usize), Worst> = BTreeMap::new();
    let mut undecided: BTreeMap<(usize, usize), (Worst, String)> = BTreeMap::new();
    let mut unbuilt: BTreeMap<usize, Failing> = BTreeMap::new();
    for k in 0..=SWEEP_STEPS {
        let t = sweep.sample(k, SWEEP_STEPS).expect("inclusive nonzero sweep intervals");
        if let Err(why) = crate::follow::stand(&mut scratch, &over.name, t) {
            out.missed.push((t, why));
            continue;
        }
        let _holding = scratch.caches.held.open();
        let (read, failed) = read(&scratch, solids);
        for (i, why) in failed {
            unbuilt.entry(i).or_insert(Failing { solid: i, at: t, samples: 0, why }).samples += 1;
        }
        let near = near(&read);
        for (n, &(x, y)) in near.iter().enumerate() {
            crate::progress::gauge(|| format!("sample {} of {}, pair {} of {}", k + 1,
                SWEEP_STEPS + 1, n + 1, near.len()));
            let pair_of = (read[x].0, read[y].0);
            let stands = Standing::of(&read[x].1, &read[y].1);
            let found = match last.get(&pair_of) {
                Some((as_last, found)) if as_last.same(&stands) => found.clone(),
                _ => pair(&scratch, &read[x], &read[y]),
            };
            last.insert(pair_of, (stands, found.clone()));
            match found {
                Found::Apart => {}
                Found::Overlap(m) => {
                    let w = overlapping.entry(pair_of)
                        .or_insert_with(|| Worst { meeting: m.clone(), at: t, samples: 0 });
                    worse(w, m, t);
                    if w.samples == 1 {
                        first(w);
                    }
                }
                Found::Undecided(m, why) => {
                    let (w, _) = undecided.entry(pair_of).or_insert_with(
                        || (Worst { meeting: m.clone(), at: t, samples: 0 }, why));
                    worse(w, m, t);
                }
            }
        }
    }
    out.near = last.len();
    undecided.retain(|p, _| !overlapping.contains_key(p));
    out.unbuilt = unbuilt.into_values().collect();
    out.overlapping = overlapping.into_values().collect();
    out.undecided = undecided.into_values().collect();
    out.overlapping.sort_by(|p, q| q.meeting.depth.total_cmp(&p.meeting.depth));
    out.undecided.sort_by(|p, q| q.0.meeting.depth.total_cmp(&p.0.meeting.depth));
    out
}

/// One more sample of a pair, `m` at `t`: kept where it is the deepest so far.
fn worse(w: &mut Worst, m: Meeting, t: f64) {
    w.samples += 1;
    if m.depth > w.meeting.depth {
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

/// Each of `solids` evaluated where `sk` stands, and those that could not be, each with why.
fn read(sk: &Sketch, solids: &[usize]) -> (Vec<Read>, Vec<(usize, String)>) {
    let (mut read, mut unbuilt) = (Vec::new(), Vec::new());
    for &i in solids {
        match evaluated(sk, i) {
            Ok(e) => read.push((i, e)),
            Err(why) => unbuilt.push((i, why)),
        }
    }
    (read, unbuilt)
}

/// A solid, by index, as it was evaluated.
type Read = (usize, Rc<EvaluatedSolid>);

/// Whether two solids whose boxes meet share material.
fn pair(sk: &Sketch, (a, ea): &Read, (b, eb): &Read) -> Found {
    let (a, b) = (*a, *b);
    let requirement = SolidRequirement::from_word(crate::constraints::SolidWord::Clear, 0.0)
        .expect("no gap is a gap");
    let measured = measure_pair(&requirement, ea, eb, None, false);
    let (interval, nearest) = match &measured {
        Ok(e) => (e.measurement().interval(), e.nearest().cloned()),
        Err(_) => (None, None),
    };
    let meeting =
        |depth: f64, within: f64, volume| Meeting { a, b, depth, within, volume, nearest };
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
fn size(a: &EvaluatedSolid, b: &EvaluatedSolid) -> f64 {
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
    let (a, b) = (exact(sk, a)?, exact(sk, b)?);
    // each about its own origin, in millimetres: `b` moved to stand about `a`'s
    let t = std::array::from_fn(|k| (b.origin[k] - a.origin[k]) * a.mm);
    let moved = b.brep.moved(&geom::Rigid { t, ..geom::Rigid::identity() });
    let common = boolean::combined(&a.brep, &moved, boolean::Op::Common, 0.0)
        .map_err(|e| e.to_string())?;
    if common.faces().is_empty() {
        return Ok(None);
    }
    let (volume, area) = (props::volume(&common),
        common.faces().iter().map(|f| props::area(&common, f)).sum::<f64>());
    // a film's boundary is its two sides, so its thickness is its volume over half its area
    let film = 2.0 * volume / area;
    if !film.is_finite() {
        return Err("what they share could not be measured".into());
    }
    let size = a.brep.size().max(b.brep.size());
    Ok((film > CONTACT * size).then(|| (film / a.mm, volume / a.mm.powi(3))))
}

/// Solid `i`'s exact B-rep: the one supplied for a swept body, else the drawing's own build.
fn exact(sk: &Sketch, i: usize) -> Result<Rc<Exact>, String> {
    match sk.supplied_exact_solid(i) {
        Some(x) if sk.is_swept(i) => Ok(x),
        _ => sk.exact_solid(i),
    }
}
