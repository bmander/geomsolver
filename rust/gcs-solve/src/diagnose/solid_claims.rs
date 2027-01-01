//! Sample coverage and geometric evidence are retained; outcomes are always derived.
use super::among::{self, AmongVerdict};
use crate::solid::{on_face::FaceVerdict, touching::TouchVerdict};
use crate::{
    clear::{self, Checking, Checkpoint},
    constraints::SpecKind,
    model::{ClearAmong, Evaluation, Sketch, SolidClaim, Sweep},
};

/// Number of uniform intervals; both endpoints are attempted.
pub const SWEEP_STEPS: usize = 36;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SolidOutcome {
    Holds,
    SampledSuccess,
    Refuted,
    Indeterminate,
}
impl SolidOutcome {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Holds => "holds",
            Self::SampledSuccess => "sampled-success",
            Self::Refuted => "refuted",
            Self::Indeterminate => "undecided",
        }
    }
    pub fn holds(self) -> Option<bool> {
        match self {
            Self::Holds | Self::SampledSuccess => Some(true),
            Self::Refuted => Some(false),
            Self::Indeterminate => None,
        }
    }
}

/// A solved pose with valid geometric evidence, or a disclosed solve/evaluation failure.
#[derive(Clone, Debug)]
pub struct SolidPose {
    parameter: Option<f64>,
    evaluation: Result<clear::GeometricEvidence, String>,
}
impl SolidPose {
    pub fn parameter(&self) -> Option<f64> {
        self.parameter
    }
    pub fn evaluation(&self) -> Result<&clear::GeometricEvidence, &str> {
        self.evaluation.as_ref().map_err(String::as_str)
    }
    pub fn holds(&self) -> Option<bool> {
        self.evaluation.as_ref().ok()?.holds()
    }
}

/// Immutable result: attempted coverage, failures and the witness cannot disagree with the verdict.
///
/// ```compile_fail
/// fn erase_failures(v: &mut gcs_solve::diagnose::SolidVerdict) {
///     v.poses.clear();
/// }
/// ```
#[derive(Clone, Debug)]
pub struct SolidVerdict {
    stmt: u32,
    text: String,
    sweep: Option<Sweep>,
    poses: Vec<SolidPose>,
    certified: Option<Result<f64, String>>,
    unit: &'static str,
    held: Vec<crate::follow::Held>,
}
impl SolidVerdict {
    pub fn stmt(&self) -> u32 {
        self.stmt
    }
    pub fn text(&self) -> &str {
        &self.text
    }
    pub fn sweep(&self) -> Option<&Sweep> {
        self.sweep.as_ref()
    }
    /// What each other parameter of the drawing was held at as its sweep ran (#1548).
    pub fn held(&self) -> &[crate::follow::Held] {
        &self.held
    }
    pub fn poses(&self) -> &[SolidPose] {
        &self.poses
    }
    /// **How much nearer than was measured the two solids may come, proved** (#61,
    /// `diagnose::certified_solids`), or what keeps it from being: asked of a claim that holds at
    /// the drawing's own pose, where margins are (`DiagnoseOptions::certify`).
    pub fn certified(&self) -> Option<Result<f64, &str>> {
        self.certified.as_ref().map(|r| r.as_ref().map(|x| *x).map_err(String::as_str))
    }
    /// The name of the unit its lengths are in.
    pub fn unit(&self) -> &'static str {
        self.unit
    }
    pub(super) fn certify(&mut self, read: Result<f64, String>) {
        self.certified = Some(read);
    }
    pub fn samples(&self) -> usize {
        if self.sweep.is_some() {
            self.poses.len()
        } else {
            0
        }
    }
    pub fn valid_samples(&self) -> impl Iterator<Item = &SolidPose> {
        self.poses.iter().filter(|p| p.evaluation.is_ok())
    }
    pub fn failures(&self) -> impl Iterator<Item = &SolidPose> {
        self.poses.iter().filter(|p| p.evaluation.is_err())
    }
    pub fn failed_samples(&self) -> Vec<f64> {
        self.failures().filter_map(SolidPose::parameter).collect()
    }
    pub fn outcome(&self) -> SolidOutcome {
        if self.counterexample().is_some() {
            return SolidOutcome::Refuted;
        }
        if self.poses.is_empty() || self.poses.iter().any(|p| p.holds() != Some(true)) {
            return SolidOutcome::Indeterminate;
        }
        if self.sweep.is_some() {
            SolidOutcome::SampledSuccess
        } else {
            SolidOutcome::Holds
        }
    }
    pub fn holds(&self) -> Option<bool> {
        self.outcome().holds()
    }
    /// The worst pose refuted: the least room measured, the first of them where it is a tie or
    /// none is measured — a sweep reports where the claim fails most, not where it starts to.
    pub fn counterexample(&self) -> Option<&SolidPose> {
        let room = |p: &SolidPose| p.evaluation().ok().and_then(|e| e.measured())
            .unwrap_or(f64::INFINITY);
        self.poses.iter().filter(|p| p.holds() == Some(false))
            .min_by(|a, b| room(a).total_cmp(&room(b)))
    }
    /// Refutations always select an actual counterexample, never an unrelated uncertain pose.
    pub fn representative(&self) -> Option<&SolidPose> {
        self.counterexample()
            .or_else(|| {
                self.valid_samples()
                    .filter_map(|pose| Some((pose, pose.evaluation().ok()?.measured()?)))
                    .min_by(|(_, a), (_, b)| a.total_cmp(b))
                    .map(|(pose, _)| pose)
            })
            .or_else(|| self.valid_samples().next())
    }
    pub fn worst(&self) -> Option<f64> {
        let p = self.representative()?;
        if p.holds() != Some(false) && p.evaluation.as_ref().ok()?.measured().is_none() {
            return None;
        }
        p.parameter
    }
    pub fn measurement(&self) -> Option<&clear::Measurement> {
        self.representative()?.evaluation.as_ref().ok().map(clear::GeometricEvidence::measurement)
    }
    pub fn measured(&self) -> Option<f64> {
        self.representative()?.evaluation.as_ref().ok()?.measured()
    }
    /// Where the reported pose was measured, and between which faces.
    pub fn nearest(&self) -> Option<&clear::Nearest> {
        self.representative()?.evaluation.as_ref().ok()?.nearest()
    }
    pub fn tolerance(&self) -> Option<f64> {
        self.representative()?.evaluation.as_ref().ok()?.tolerance()
    }
}

/// Claim `c` measured on the drawing `sk` at the pose it stands in: a swept operand from its exact
/// B-rep where this kernel builds one, as the drawing reads it (#615) — a copy re-placed along a
/// roll, stood at an instant of a parameter or solved at a sample is a pose of the drawing too, and
/// a placement's build is its source's, moved (#904 A11: a gear train stood at each sample meshed
/// both gears' fields, minutes a pose, where their builds are made once).
fn geometry(sk: &Sketch, c: &SolidClaim) -> Result<clear::GeometricEvidence, String> {
    supply(sk, c);
    // a pose of a sweep is measured however far apart the two stand: the report says where along it
    // they come nearest, which a bound at each pose does not tell
    let read = if c.over.is_some() { clear::measure } else { clear::evaluate };
    read(sk, &c.requirement, c.a as usize, c.b as usize, crate::solid::REPORT_UNIT).into_evidence()
}

/// Claim `c`'s operands supplied their exact B-reps where this kernel builds them: a swept operand
/// is measured from its exact B-rep, as the drawing reads it, and from its field only where the
/// build is refused, for the field's mesher may fail on a body that builds exactly (#615).
fn supply(sk: &Sketch, c: &SolidClaim) {
    let policy = crate::solid::ApproximationPolicy::from_unit(crate::solid::REPORT_UNIT);
    for i in [c.a as usize, c.b as usize] {
        // an evaluation already in hand, moved where the operand stands, reads no build: a bevel
        // pair's member placed at a claim's sample was built exactly again, 8 s a pose, for an
        // evaluation remembered from the first
        if sk.built_solid(i, policy).is_some_and(|r| r.is_ok()) { continue }
        crate::brep::export::supply_exact_of(sk, i)
    }
}

/// How the claim in hand is judged, pose by pose: what it read once, before its first pose.
enum Poses {
    /// The drawing's own pose, once — a claim over no sweep.
    Current,
    /// Along a motion's roll with one operand the only placement it moves: both operands evaluated
    /// once and that placement moved rigidly at each roll (`clear::evaluate_moved`).
    Rigid {
        family: crate::motion::Family,
        home: crate::envelope::Motion,
        at: f64,
        a_moves: bool,
        a: std::rc::Rc<crate::solid::EvaluatedSolid>,
        b: std::rc::Rc<crate::solid::EvaluatedSolid>,
    },
    /// Along a motion's roll otherwise: a copy of the drawing re-placed per roll, every solid
    /// placed under the motion at its `at:` advanced by the roll and nothing solved again, keeping
    /// its evaluated solids against what they read.
    Replaced { scratch: Sketch, placed: Vec<(usize, f64)> },
    /// Over a free parameter: a copy solved again at each sample.
    Solved,
    /// Over a declared parameter (#633): a copy of the drawing stood at each sample on the branch
    /// its march carried (`follow::stand`), which places what is drawn in a frame whose value
    /// reads the parameter where that value puts it (#697).
    Stood { scratch: Sketch },
    /// Every pose fails, for this reason: what the roll reads could not be read.
    Failing(String),
}

/// What the claim in hand reads once, before its first pose.
fn poses_of(sk: &Sketch, c: &SolidClaim) -> Poses {
    use crate::model::SolidDef;
    let Some(sw) = &c.over else { return Poses::Current };
    let Some(m) = sw.motion() else {
        return if sw.is_declared() { stood(sk, c, sw.name()) } else { Poses::Solved };
    };
    let placed: Vec<(usize, f64)> = sk.solids.iter().enumerate().filter_map(|(i, s)| match &s.def {
        SolidDef::Placed { motion, at, .. } if *motion == m => Some((i, at.value)),
        _ => None,
    }).collect();
    // how many placements under the motion solid `i` reads, itself included
    let moving = |i: usize| {
        let (mut pending, mut seen, mut count) = (vec![i], std::collections::BTreeSet::new(), 0);
        while let Some(j) = pending.pop() {
            if !seen.insert(j) { continue; }
            count += usize::from(placed.iter().any(|&(p, _)| p == j));
            pending.extend(sk.solids[j].operands().into_iter().map(|o| o as usize));
        }
        count
    };
    let (a, b) = (c.a as usize, c.b as usize);
    let rigid = match (moving(a), moving(b)) {
        // read from the exact solids where each pose stands them, not from one evaluation moved
        _ if c.requirement.pressed().is_some() => None,
        (1, 0) => placed.iter().find(|&&(p, _)| p == a).map(|&(_, at)| (true, at)),
        (0, 1) => placed.iter().find(|&&(p, _)| p == b).map(|&(_, at)| (false, at)),
        _ => None,
    };
    let Some((a_moves, at)) = rigid else { return Poses::Replaced { scratch: sk.clone(), placed } };
    let policy = crate::solid::ApproximationPolicy::from_unit(crate::solid::REPORT_UNIT);
    let read = || -> Result<Poses, String> {
        supply(sk, c);
        let family = crate::motion::Family::read(sk, m as usize)?;
        let home = family.at(at)?.inverse();
        let (a, b) = (sk.evaluated_solid(a, policy)?, sk.evaluated_solid(b, policy)?);
        Ok(Poses::Rigid { family, home, at, a_moves, a, b })
    };
    read().unwrap_or_else(Poses::Failing)
}

/// What a claim over the declared parameter `name` reads once: the drawing's march along it, and
/// claim `c`'s operands built and evaluated where the drawing stands — kept in what the copy it is
/// stood on shares with it, so each pose moves them and every claim over the parameter reads the
/// one build (the planetary's two claims each built its gears' exact B-reps again, 10 s a claim).
fn stood(sk: &Sketch, c: &SolidClaim, name: &str) -> Poses {
    match crate::follow::followed(sk, name).as_ref() {
        Ok(_) => {
            supply(sk, c);
            let policy = crate::solid::ApproximationPolicy::from_unit(crate::solid::REPORT_UNIT);
            for i in [c.a as usize, c.b as usize] {
                let _ = sk.evaluated_solid(i, policy);
            }
            Poses::Stood { scratch: sk.clone() }
        }
        Err(e) => Poses::Failing(e.clone()),
    }
}

/// The pose of claim `c` at the instant `t` of a declared parameter: `scratch` stood there.
fn stood_pose(scratch: &mut Sketch, c: &SolidClaim, sw: &Sweep, t: f64) -> SolidPose {
    let evaluation = stood_at(scratch, sw, t).and_then(|()| geometry(scratch, c));
    SolidPose { parameter: Some(t), evaluation }
}

/// The pose of claim `c` at sample `t` of its sweep, solved again on a copy of the drawing.
fn sampled_pose(sk: &Sketch, c: &SolidClaim, sw: &Sweep, t: f64) -> SolidPose {
    let evaluation = solved_at(sk, sw, t).and_then(|scratch| geometry(&scratch, c));
    SolidPose { parameter: Some(t), evaluation }
}

/// A copy of the drawing solved with the free variable `sw` runs over held at `t`.
fn solved_at(sk: &Sketch, sw: &Sweep, t: f64) -> Result<Sketch, String> {
    let mut scratch = sk.clone();
    if scratch.free_dimensions.get(&sw.over.name) != Some(&sw.over.dim) {
        return Err("sweep parameter dimension changed since validation".into());
    }
    let p = *scratch.free_vars.get(sw.name()).ok_or("sweep parameter no longer exists")?;
    let p = scratch.params.get_mut(p as usize).ok_or("invalid sweep parameter reference")?;
    p.value = t;
    p.fixed = true;
    scratch.caches.solid.borrow_mut().clear();
    let solved = crate::solve::solve(&mut scratch, Default::default());
    if !solved.success {
        return Err(format!("solve failed: {}", solved.message));
    }
    Ok(scratch)
}

/// `scratch` stood at `t` of the declared parameter `sw` runs over: in a window that passes the
/// start of a whole turn (#74), the instant it is a turn on from, where the drawing comes round.
fn stood_at(scratch: &mut Sketch, sw: &Sweep, t: f64) -> Result<(), String> {
    crate::follow::turned(scratch, sw.name(), t)
        .and_then(|t| crate::follow::stand(scratch, sw.name(), t))
        .map_err(|e| format!("not followed to {}: {e}", crate::vocab::num(t)))
}

/// **The drawing along a sweep, for a claim over what it measures** (#74): stood at any place of a
/// declared parameter, or solved again with a free variable held there.  A frame's roll moves
/// placed solids and no geometry, so it is no sweep of this.
pub struct Along<'a> {
    sk: &'a Sketch,
    sw: &'a Sweep,
    scratch: Option<Sketch>,
}

impl<'a> Along<'a> {
    pub fn new(sk: &'a Sketch, sw: &'a Sweep) -> Along<'a> {
        Along { sk, sw, scratch: sw.is_declared().then(|| sk.clone()) }
    }

    /// Where it is read first, in order: the places a swept claim about solids is judged at
    /// (`ClaimJudge`), and every station of a declared parameter's march, which is closer spaced
    /// where the drawing turns faster and is in hand.
    pub fn samples(&self) -> Vec<f64> {
        let mut at: Vec<f64> = (0..=SWEEP_STEPS)
            .map(|k| self.sw.sample(k, SWEEP_STEPS).expect("inclusive nonzero sweep intervals"))
            .collect();
        if self.scratch.is_some() {
            at.extend(crate::follow::stations_in(self.sk, self.sw.name(), self.sw.over.span()));
        }
        at.sort_by(f64::total_cmp);
        // a station a rounding from a sample is that sample
        let near = 1e-9 * (self.sw.to() - self.sw.from()).abs();
        at.dedup_by(|b, a| *b - *a <= near);
        at
    }

    /// What `read` reads of the drawing at `t`, or why the drawing is not there.
    pub fn at<T>(&mut self, t: f64, read: impl FnOnce(&Sketch) -> T) -> Result<T, String> {
        match &mut self.scratch {
            Some(s) => stood_at(s, self.sw, t).map(|()| read(s)),
            None => solved_at(self.sk, self.sw, t).map(|s| read(&s)),
        }
    }
}

/// How many poses claim `c` is judged at: the drawing's own, or each sample of its sweep.
fn pose_count(c: &SolidClaim) -> usize {
    if c.over.is_some() { SWEEP_STEPS + 1 } else { 1 }
}

/// Whether the pose `sk` stands in satisfies its constraints: what a claim read there, and at no
/// other pose, is judged at.
pub fn current_pose(sk: &Sketch) -> Result<(), String> {
    let mut sys = crate::system::System::new(sk);
    let z = sys.z0(sk);
    let residual = sys.max_relative_residual(&z);
    if residual.is_finite() && residual < super::DiagnoseOptions::default().tol {
        Ok(())
    } else {
        Err("current pose does not satisfy the drawing's constraints".to_string())
    }
}

/// The most facets kept for claims later than the next (`Meshes`): some 400 MB, three discs 60 mm
/// across rounded at the rim, and room for the castings most of an assembly's claims are of (at
/// 500,000 the differential's case and housing, 502,000 between them, were each meshed twice).
const WAITING: usize = 750_000;

/// **The evaluations the judging made, let go once no claim to come reads them** (#1888).  Each
/// claim reads two solids and there may be thousands of claims, so what is held is the pair in
/// hand, what the next claim reads, and of what claims after it read the soonest read, up to
/// `WAITING` facets: a solid many claims name is meshed once and not once a claim, and a drawing
/// whose claims come back to every solid in the end does not hold them all.  An evaluation
/// that was there before the judging is its reader's, and stays.
#[derive(Default)]
struct Meshes {
    /// The claims each solid's evaluation is read by, in order: its own, and as one of a binding
    /// placed.  Read off the drawing at the first claim.
    own: std::collections::BTreeMap<usize, Vec<usize>>,
    placed: std::collections::BTreeMap<usize, Vec<usize>>,
    made: std::collections::BTreeSet<Evaluation>,
}

impl Meshes {
    fn of(sk: &Sketch) -> Meshes {
        let mut m = Meshes::default();
        for (k, c) in sk.solid_claims.iter().enumerate() {
            for i in [c.a as usize, c.b as usize] {
                m.placed.entry(i).or_default().push(k);
                for j in sk.evaluated_from(i) { m.own.entry(j).or_default().push(k); }
            }
        }
        // the claims of every pair come after, each reading all of its solids
        for (k, c) in sk.clear_among.iter().enumerate() {
            for i in c.solids(sk) {
                m.placed.entry(i).or_default().push(sk.solid_claims.len() + k);
                for j in sk.evaluated_from(i) {
                    m.own.entry(j).or_default().push(sk.solid_claims.len() + k);
                }
            }
        }
        m
    }

    /// Claim `claim` is the next to judge: let go what need not be kept for it and those after, of
    /// which `most` facets wait.
    fn settle(&mut self, sk: &Sketch, claim: usize, most: usize) {
        let next = |e: Evaluation| {
            let read = if matches!(e, Evaluation::Own(_)) { &self.own } else { &self.placed };
            let by = read.get(&e.solid())?;
            by.get(by.partition_point(|&k| k < claim)).copied()
        };
        let mut held: Vec<(usize, Evaluation)> =
            self.made.iter().map(|&e| (next(e).unwrap_or(usize::MAX), e)).collect();
        held.sort();
        let mut waiting = 0;
        for (read, e) in held {
            if read > claim {
                let size = sk.caches.facets(e);
                if read == usize::MAX || waiting + size > most {
                    sk.caches.let_go(e);
                    self.made.remove(&e);
                    continue;
                }
                waiting += size;
            }
        }
    }
}

/// **The drawing's claims about solids, judged a pose at a time** (`step`), so a host can say
/// where the judging stands between poses and drop it for a newer drawing: a claim over a sweep
/// is 37 poses, each a solid evaluated, and a drawing's claims take seconds.  `judge_solids` is
/// this run to the end, so a claim is judged one way whoever asks.
///
/// The judge holds no drawing: each step is handed the one it was made for.
pub struct ClaimJudge {
    /// Whether the drawing's own pose satisfies its constraints — what a claim over no sweep reads.
    current_pose: Result<(), String>,
    /// The claim in hand, by its index in `Sketch::solid_claims`.
    claim: usize,
    /// What the claim in hand read before its first pose.
    reading: Option<Poses>,
    /// Its poses judged so far.
    poses: Vec<SolidPose>,
    verdicts: Vec<SolidVerdict>,
    /// The claims that no two of several solids share material (`Sketch::clear_among`), read after
    /// those of a pair, and the check of the one in hand.
    among: Vec<AmongVerdict>,
    checking: Option<Result<Checking, String>>,
    /// The curves said to lie on a face (`Sketch::on_faces`), read last.
    on_faces: Vec<FaceVerdict>,
    /// The faces claimed to touch (`Sketch::face_touches`), read after those.
    face_touches: Vec<TouchVerdict>,
    /// What it has meshed of the drawing's solids, read from the first claim on.
    meshes: Option<Meshes>,
    /// The most facets kept for claims later than the next (`WAITING`).
    waiting: usize,
}

impl ClaimJudge {
    pub fn new(sk: &Sketch) -> ClaimJudge {
        // A single-pose claim must describe the current drawing, not a newly solved copy.
        // Check once for all such claims; sweeps solve and validate their own attempted poses.
        let current_pose = if sk.solid_claims.iter().any(|c| c.over.is_none())
            || sk.clear_among.iter().any(|c| c.over.is_none())
            || !sk.face_touches.is_empty() { current_pose(sk) } else { Ok(()) };
        ClaimJudge {
            current_pose, claim: 0, reading: None, poses: Vec::new(), verdicts: Vec::new(),
            among: Vec::new(), checking: None, on_faces: Vec::new(), face_touches: Vec::new(),
            meshes: None, waiting: WAITING,
        }
    }

    /// The same judge, keeping no more than `facets` for claims later than the next.
    pub fn keeping(self, facets: usize) -> ClaimJudge {
        ClaimJudge { waiting: facets, ..self }
    }

    /// Whether every claim of `sk` is judged.
    pub fn done(&self, sk: &Sketch) -> bool {
        self.claim >= sk.solid_claims.len() && self.among.len() >= sk.clear_among.len()
            && self.on_faces.len() >= sk.on_faces.len()
            && self.face_touches.len() >= sk.face_touches.len()
    }

    /// Judge the next pose of `sk`, the drawing the judge was made for: whether every claim is now
    /// judged.
    pub fn step(&mut self, sk: &Sketch) -> bool {
        let Some(c) = sk.solid_claims.get(self.claim) else {
            if let Some(c) = sk.clear_among.get(self.among.len()) {
                self.step_among(sk, c);
                return self.done(sk);
            }
            if let Some(m) = sk.on_faces.get(self.on_faces.len()) {
                self.on_faces.push(crate::solid::on_face::verdict(sk, m));
            } else if let Some(t) = sk.face_touches.get(self.face_touches.len()) {
                let read = crate::solid::touching::verdict(sk, t, &self.current_pose);
                self.face_touches.push(read);
            }
            return self.done(sk);
        };
        let before = sk.caches.evaluations();
        let pose = self.pose(sk, c);
        self.poses.push(pose);
        let meshes = self.meshes.get_or_insert_with(|| Meshes::of(sk));
        meshes.made.extend(sk.caches.evaluations().difference(&before));
        if self.poses.len() >= pose_count(c) {
            self.verdicts.push(SolidVerdict {
                stmt: c.stmt,
                text: describe_solid_claim(sk, c),
                sweep: c.over.clone(),
                poses: std::mem::take(&mut self.poses),
                certified: None,
                unit: sk.units.name(),
                held: c.over.as_ref()
                    .map_or(Vec::new(), |sw| crate::follow::held_beside(sk, sw.name())),
            });
            self.reading = None;
            self.claim += 1;
            meshes.settle(sk, self.claim, self.waiting);
        }
        self.done(sk)
    }

    /// The next solid or pair of claim `c`, the one in hand, that no two solids share material.
    fn step_among(&mut self, sk: &Sketch, c: &ClearAmong) {
        let before = sk.caches.evaluations();
        let stands = &self.current_pose;
        let checking = self.checking.get_or_insert_with(|| among::check(sk, c, stands));
        // (asked again here, so that a build of the solver without solids links none of it)
        let done = match checking {
            Ok(checking) if crate::solid::EVALUATES => checking.done() || checking.step(sk),
            _ => true,
        };
        let meshes = self.meshes.get_or_insert_with(|| Meshes::of(sk));
        meshes.made.extend(sk.caches.evaluations().difference(&before));
        if done {
            let found = self.checking.take().expect("the check in hand").map(|c| c.found());
            self.among.push(AmongVerdict::of(c, found));
            meshes.settle(sk, sk.solid_claims.len() + self.among.len(), self.waiting);
        }
    }

    /// Judge the claim in hand that no two solids share material to its end.
    fn finish_among(&mut self, sk: &Sketch, c: &ClearAmong) {
        let k = self.among.len();
        while self.among.len() == k {
            if let Some(Ok(checking)) = &self.checking {
                crate::progress::gauge(|| checking.progress(sk).doing);
            }
            self.step_among(sk, c);
        }
    }

    /// Claim `c`, the one in hand, at its next pose: undecided where this build evaluates no
    /// solids.
    fn pose(&mut self, sk: &Sketch, c: &SolidClaim) -> SolidPose {
        let k = self.poses.len();
        let sample = |k: usize| c.over.as_ref()
            .map(|sw| sw.sample(k, SWEEP_STEPS).expect("inclusive nonzero sweep intervals"));
        if !crate::solid::EVALUATES {
            let evaluation = Err(crate::solid::UNEVALUATED.into());
            return SolidPose { parameter: sample(k), evaluation };
        }
        match self.reading.get_or_insert_with(|| poses_of(sk, c)) {
            Poses::Current => SolidPose {
                parameter: None,
                evaluation: self.current_pose.clone().and_then(|()| geometry(sk, c)),
            },
            Poses::Rigid { family, home, at, a_moves, a, b } => {
                let t = sample(k).expect("a roll is a sweep");
                let evaluation = family.at(*at + t.to_radians()).map(|now| home.then(now))
                    .and_then(|pose| {
                        if !*a_moves {
                            return clear::evaluate_moved(&c.requirement, a, b, pose);
                        }
                        // `a` held still and `b` moved back, then the points where `a` stands
                        clear::evaluate_moved(&c.requirement, a, b, pose.inverse())
                            .map(|e| e.moved(pose))
                    });
                SolidPose { parameter: Some(t), evaluation }
            }
            Poses::Replaced { scratch, placed } => {
                let t = sample(k).expect("a roll is a sweep");
                for &(i, at) in placed.iter() {
                    let def = &mut scratch.solids[i].def;
                    if let crate::model::SolidDef::Placed { at: a, .. } = def {
                        a.value = at + t.to_radians();
                    }
                }
                SolidPose { parameter: Some(t), evaluation: geometry(scratch, c) }
            }
            Poses::Stood { scratch } => {
                let t = sample(k).expect("a declared parameter's claim is a sweep");
                stood_pose(scratch, c, c.over.as_ref().expect("a sweep"), t)
            }
            Poses::Solved => {
                let t = sample(k).expect("a free parameter's claim is a sweep");
                sampled_pose(sk, c, c.over.as_ref().expect("a sweep"), t)
            }
            Poses::Failing(e) => SolidPose { parameter: sample(k), evaluation: Err(e.clone()) },
        }
    }

    /// Judge the rest of the claim in hand: whether every claim is now judged.
    fn finish_claim(&mut self, sk: &Sketch) -> bool {
        let claim = self.claim;
        while self.claim == claim {
            if self.step(sk) { return true; }
        }
        false
    }

    /// Where the judging stands: the claim in hand (counted from 0) of how many, and its poses
    /// judged of how many — `claim` equal to `claims` once every one is.
    pub fn progress(&self, sk: &Sketch) -> ClaimProgress {
        let c = sk.solid_claims.get(self.claim);
        let among = sk.clear_among.get(self.among.len()).filter(|_| c.is_none());
        // (one pose each, of the curves on faces and then the faces that touch)
        let on = sk.on_faces.get(self.on_faces.len()).map(|m| (m.text(sk), m.stmt))
            .or_else(|| sk.face_touches.get(self.face_touches.len()).map(|t| (t.text(sk), t.stmt)))
            .filter(|_| c.is_none() && among.is_none());
        ClaimProgress {
            claim: self.claim + self.among.len() + self.on_faces.len() + self.face_touches.len(),
            claims: sk.solid_claims.len() + sk.clear_among.len() + sk.on_faces.len()
                + sk.face_touches.len(),
            pose: self.poses.len(),
            poses: c.map_or((among.is_some() || on.is_some()) as usize, pose_count),
            check: among.and(self.checking.as_ref()).and_then(|c| c.as_ref().ok())
                .map(|c| c.progress(sk)),
            stmt: c.map(|c| c.stmt).or_else(|| among.map(|c| c.stmt)).or_else(|| on.as_ref().map(|o| o.1)),
            text: c.map(|c| describe_solid_claim(sk, c)).or_else(|| among.map(ClearAmong::text))
                .or(on.map(|o| o.0)),
        }
    }

    /// The verdicts so far, in the drawing's order.
    pub fn verdicts(&self) -> &[SolidVerdict] {
        &self.verdicts
    }

    /// The verdicts so far on the claims that no two solids share material, in the drawing's order.
    pub fn among(&self) -> &[AmongVerdict] {
        &self.among
    }

    /// The curves on faces read so far, in the drawing's order.
    pub fn on_faces(&self) -> &[FaceVerdict] {
        &self.on_faces
    }

    /// The faces claimed to touch read so far, in the drawing's order.
    pub fn face_touches(&self) -> &[TouchVerdict] {
        &self.face_touches
    }

    pub fn into_verdicts(self) -> Vec<SolidVerdict> {
        self.verdicts
    }
}

/// Where a `ClaimJudge` stands.
#[derive(Clone, Debug, PartialEq)]
pub struct ClaimProgress {
    /// The claim in hand, counted from 0, and how many there are.
    pub claim: usize,
    pub claims: usize,
    /// Its poses judged, and how many it is judged at.
    pub pose: usize,
    pub poses: usize,
    /// Where the check of its pairs stands, of one that no two solids share material.
    pub check: Option<Checkpoint>,
    /// The claim in hand as the report words it (`claim a clear(1mm) b`), and its statement.
    pub text: Option<String>,
    pub stmt: Option<u32>,
}

impl ClaimProgress {
    /// The fraction of the judging done, every claim weighed alike.
    pub fn fraction(&self) -> f64 {
        if self.claims == 0 { return 1.0; }
        let within = match &self.check {
            Some(check) => check.fraction,
            None if self.poses == 0 => 0.0,
            None => self.pose as f64 / self.poses as f64,
        };
        ((self.claim as f64 + within) / self.claims as f64).min(1.0)
    }

    /// What is being done, as a host says it: `judging claim a clear(1mm) b (2 of 3), pose 5 of
    /// 37`, and `judged 3 claims` once all are.
    pub fn doing(&self) -> String {
        let Some(text) = &self.text else {
            let s = if self.claims == 1 { "" } else { "s" };
            return format!("judged {} claim{s}", self.claims);
        };
        let mut said = format!("judging {text}");
        if self.claims > 1 { said += &format!(" ({} of {})", self.claim + 1, self.claims); }
        if self.poses > 1 { said += &format!(", pose {} of {}", self.pose + 1, self.poses); }
        if let Some(check) = &self.check { said += &format!(", {}", check.doing); }
        said
    }
}

/// Every claim of the drawing about two solids judged, each said to whoever listens
/// (`progress::during`).
pub fn judge_solids(sk: &Sketch) -> Vec<SolidVerdict> {
    let mut judge = ClaimJudge::new(sk);
    judge_pairs(&mut judge, sk);
    judge.into_verdicts()
}

/// And with them every claim that no two of several share material, by the one judge.
pub fn judge_all_solids(sk: &Sketch) -> (Vec<SolidVerdict>, Vec<AmongVerdict>) {
    let mut judge = ClaimJudge::new(sk);
    judge_pairs(&mut judge, sk);
    for c in &sk.clear_among {
        crate::progress::during(|| crate::progress::Work::claim(c.text(), c.stmt),
                                || judge.finish_among(sk, c));
    }
    (judge.verdicts, judge.among)
}

fn judge_pairs(judge: &mut ClaimJudge, sk: &Sketch) {
    while judge.claim < sk.solid_claims.len() {
        let c = &sk.solid_claims[judge.claim];
        let judged =
            || crate::progress::Work::claim(describe_solid_claim(sk, c), c.stmt);
        crate::progress::during(judged, || judge.finish_claim(sk));
    }
}

/// **A claim about two solids, in the core's own words** (§9.8).
///
/// `io::describe`'s rule one stratum out: what a front end shows is what the core says, so a
/// constraint list, a terminal report and a program panel cannot spell one statement three ways.
pub fn describe_solid_claim(sk: &Sketch, c: &SolidClaim) -> String {
    let name = |i: u32| {
        sk.solids
            .get(i as usize)
            .map(|s| s.name.clone())
            .unwrap_or_else(|| format!("#{i}"))
    };
    let gap = c
        .requirement
        .gap()
        .map(|gap| {
            format!(
                "({})",
                if gap.text().is_empty() {
                    crate::expr::reading(SpecKind::Length, gap.value())
                } else {
                    gap.text().to_string()
                }
            )
        })
        .unwrap_or_default();
    let head = match &c.over {
        None => String::new(),
        Some(s) => format!(
            "over {} in ({}, {}): ",
            s.name(),
            crate::vocab::num(s.from()),
            crate::vocab::num(s.to())
        ),
    };
    let (a, b) = (name(c.a), name(c.b));
    // containment is what holds of every point of one (#783 P3): `every q in a: q in b`, its
    // point named apart from both solids, as the canonical printer writes it
    if matches!(c.requirement, crate::model::SolidRequirement::Inside) {
        let q = ["q", "p", "x"].into_iter().find(|v| *v != a && *v != b).unwrap_or("q");
        return format!("claim {head}every {q} in {a}: {q} in {b}");
    }
    format!("claim {head}{a} {}{gap} {b}", c.requirement.word().as_str())
}
