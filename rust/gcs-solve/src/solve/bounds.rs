//! **A bound chooses the root** (§9.6): how a bound reads on the drawing, the point it
//! measures carried across its edge, and a document solve steered to the root where every
//! bound holds — and every orientation the document states (#157, `orientations`).

use crate::constraints::Constraint;
use crate::model::{EntKind, EntRef, Sketch};
use crate::newton;
use crate::system::System;

use super::{orientations, BlockMode, SolveOpts, SolveResult, BOUND_BROKEN, ORIENTATION_BROKEN};

/// How many bounds one solve steers, each once (`System::steer`).
const STEER_ROUNDS: usize = 4;

/// How many of the places a choice's point aims at it is led to (`System::led`): the mirror, and
/// farther.
const AIMS: usize = 2;

/// How far past its edge, as a fraction of the drawing's extent, a bound still holds: the
/// solve's own relative tolerance, so a bound the solution stands on holds.
const STEER_TOL: f64 = 1e-6;

/// A bound as the drawing reads it (§9.6): what the steering, the elaborator and the diagnosis
/// all ask, from one reading.
#[derive(Clone, Debug)]
pub struct BoundReading {
    /// Whether it holds — within the solve's own tolerance, so one the solution stands on does.
    pub holds: bool,
    /// Whether the solution stands on its edge.
    pub edge: bool,
    /// Where a point carried across it aims, nearest first (`Bound::aims`): the mirror of the
    /// reading, then farther past the edge.
    pub aims: Vec<f64>,
}

/// How bound `c` reads on the drawing, `tol` the solve's own (`bound_tol`); `None` for a
/// constraint that is no bound, for a limit along a parameter (`limits`), and for a bound claimed,
/// which asks of the solution there is and chooses none (`claim_reading`).
pub fn bound_reading(
    sk: &Sketch,
    c: &crate::constraints::Constraint,
    tol: f64,
) -> Option<BoundReading> {
    if c.claim { None } else { claim_reading(sk, c, tol) }
}

/// The same of a bound whether it is stated or claimed: one verdict, so the two cannot disagree.
pub fn claim_reading(
    sk: &Sketch,
    c: &crate::constraints::Constraint,
    tol: f64,
) -> Option<BoundReading> {
    let b = c.bound.filter(|_| c.over.is_none())?;
    let m = c.reading(sk)?;
    let lo = c.args[c.kind.dimension_slot()?].num();
    // `tol` is a length, the solve's relative tolerance over the drawing's extent; an angle is
    // held to the relative tolerance itself (#217): a cone's side read off the angle a point makes
    // with its axis, a grow of a hundredth of a millimetre on a drawing hundreds across, is a
    // turn smaller than the length tolerance read as radians
    let tol = if reads_angle(c) { tol / sk.extent() } else { tol };
    let edge = (m - lo).abs() <= tol || b.hi.is_some_and(|hi| (m - hi).abs() <= tol);
    let aims = b.aims(lo, m, c.reading_range());
    Some(BoundReading { holds: b.holds(lo, m, tol), edge, aims })
}

/// Whether bound `c` reads an angle: held to the solve's relative tolerance itself, not a
/// length's over the drawing's extent read as radians (`bound_reading`, `across`).
pub(super) fn reads_angle(c: &Constraint) -> bool {
    c.kind.dimension_kind() == crate::constraints::SpecKind::Angle
}

/// How far past its edge a bound still holds: the solve's own relative tolerance, over the
/// drawing's extent.
pub fn bound_tol(sk: &Sketch) -> f64 {
    STEER_TOL * sk.extent()
}

/// Whether every bound holds on the drawing as it stands (§9.6).
pub fn bounds_hold(sk: &Sketch) -> bool {
    let tol = bound_tol(sk);
    // one read along a curve is the drawing's at home, and no station's of its march (#74)
    let along = crate::follow::limited();
    sk.constraints.iter().filter(|c| along || c.ranged.is_none())
        .all(|c| bound_reading(sk, c, tol).is_none_or(|r| r.holds))
}

/// Every bound the drawing breaks that a solve can be steered across (`CKind::steers`), by
/// index, with where its point aims, nearest first.
fn broken(sk: &Sketch) -> Vec<(usize, Vec<f64>)> {
    let tol = bound_tol(sk);
    sk.constraints.iter().enumerate().filter(|(_, c)| c.steers())
        .filter_map(|(i, c)| bound_reading(sk, c, tol).filter(|r| !r.holds).map(|r| (i, r.aims)))
        .collect()
}

/// The parameters a solve moves, the ones `across` may step: asked once a pass, since nothing
/// carried changes which they are.
pub(super) fn movable(sk: &Sketch) -> std::collections::BTreeSet<u32> {
    sk.free_indices().into_iter().map(|i| i as u32).collect()
}

/// What a solve is steered to hold (§9.6): a bound, by its constraint's index, or an orientation
/// the document states (#157), by its record's key.
#[derive(Clone, Debug, PartialEq)]
pub(super) enum Choice {
    Bound(usize),
    Orientation(String),
}

/// Every choice the drawing breaks that a solve can be steered to, with where its point aims,
/// nearest first: the bounds (`broken`), then the stated orientations (`orientations`).
fn choices_broken(sk: &Sketch, free: &std::collections::BTreeSet<u32>) -> Vec<(Choice, Vec<f64>)> {
    let bounds = broken(sk).into_iter().map(|(ci, aims)| (Choice::Bound(ci), aims));
    let turns = orientations::broken_aims(sk, free).into_iter()
        .map(|(k, aims)| (Choice::Orientation(k), aims));
    bounds.chain(turns).collect()
}

impl Choice {
    /// Carry its point to where it reads `aim` (`across`, `orientations::across`).
    pub(super) fn across(&self, sk: &mut Sketch, aim: f64, free: &std::collections::BTreeSet<u32>)
        -> Option<usize> {
        match self {
            Choice::Bound(ci) => across(sk, *ci, aim, free),
            Choice::Orientation(k) => orientations::across(sk, k, aim, free),
        }
    }

    /// Where its point aims, nearest first, where it does not hold on the drawing as it stands;
    /// `None` where it holds, or no point of it can be carried.  `tol` is the solve's own,
    /// `bound_tol(sk)`.
    pub(super) fn aim(&self, sk: &Sketch, tol: f64, free: &std::collections::BTreeSet<u32>)
        -> Option<f64> {
        match self {
            Choice::Bound(ci) => bound_reading(sk, &sk.constraints[*ci], tol)
                .filter(|r| !r.holds)
                .and_then(|r| r.aims.first().copied()),
            Choice::Orientation(k) => orientations::aim(sk, k, tol, free),
        }
    }

    /// Its point stood where the choice holds, for the rest of the drawing to follow
    /// (`System::led`): where it is, if it holds as the drawing stands, else carried across to
    /// the `nth` of where it aims.  The point, or `None` where there is no such place.
    fn led(&self, sk: &mut Sketch, nth: usize, free: &std::collections::BTreeSet<u32>)
        -> Option<usize> {
        let tol = bound_tol(sk);
        let (now, aims) = match self {
            Choice::Bound(ci) => {
                let c = &sk.constraints[*ci];
                (c.reading(sk), bound_reading(sk, c, tol)?.aims)
            }
            Choice::Orientation(k) => {
                (orientations::reading(sk, k, free), orientations::aims(sk, k, tol, free))
            }
        };
        let aim = if self.holds(sk) { now? } else { *aims.get(nth)? };
        self.across(sk, aim, free)
    }

    /// Whether it holds on the drawing as it stands.
    pub(super) fn holds(&self, sk: &Sketch) -> bool {
        let tol = bound_tol(sk);
        match self {
            Choice::Bound(ci) => {
                bound_reading(sk, &sk.constraints[*ci], tol).is_some_and(|r| r.holds)
            }
            Choice::Orientation(k) => orientations::holds(sk, k, tol).unwrap_or(false),
        }
    }
}

/// **A bound chooses the seed's side** (§9.6): each bound the pose breaks has the point it
/// measures carried across its edge (`across`), and each orientation the document states that it
/// breaks a point of its triangle across the line through the other two (#157,
/// `orientations::across`) — what the elaborator asks of the seeds, before what is seeded from
/// them is read.  An orientation whose line, through the two points not carried, runs through
/// one of `unseeded` — a point nothing seeded, standing where its creation order scattered it —
/// is not carried (#904 A13): the seeds draw no line there, and a side read against it is noise,
/// which the solve's steering reads on the solution instead.  The points carried.
pub fn cross_bounds(sk: &mut Sketch, unseeded: &std::collections::BTreeSet<usize>) -> Vec<usize> {
    let free = movable(sk);
    let mut moved: Vec<usize> =
        broken(sk).into_iter().filter_map(|(ci, aims)| across(sk, ci, aims[0], &free)).collect();
    let seeded = |k: &String| orientations::line_of(sk, k, &free)
        .is_some_and(|l| l.iter().all(|p| !unseeded.contains(p)));
    let turns: Vec<(String, Vec<f64>)> =
        orientations::broken_aims(sk, &free).into_iter().filter(|(k, _)| seeded(k)).collect();
    for (k, aims) in turns {
        if let Some(q) = aims.first().and_then(|&aim| orientations::across(sk, &k, aim, &free)) {
            if !moved.contains(&q) {
                moved.push(q);
            }
        }
    }
    moved
}

/// Carry the point bound `ci` measures across its edge, to where the bound reads `aim`: the last
/// of its point operands with a coordinate the solve moves, by Newton steps on the reading alone
/// over those coordinates (by differences, so a reading through a lift or a squared kernel is
/// the same question), its twins and their lifts brought to where it stands.  What a seed on the
/// bound's side would have been.  The point moved, or `None` where none can be, or the reading
/// will not come round.
pub(super) fn across(
    sk: &mut Sketch,
    ci: usize,
    aim: f64,
    free: &std::collections::BTreeSet<u32>,
) -> Option<usize> {
    let c = sk.constraints[ci].clone();
    if c.kind == crate::constraints::CKind::CurvePlace {
        return along(sk, &c, aim, free);
    }
    // the point operands, last first, then the other operands' points — a cone's angle is
    // between two lines, and the point it measures is the end of the second
    let is_point = |e: &EntRef| e.kind == crate::model::EntKind::Point;
    let (pts, others): (Vec<EntRef>, Vec<EntRef>) =
        c.entities().into_iter().rev().partition(is_point);
    let mut points = pts;
    for e in others {
        points.extend(sk.children(e).into_iter().rev().filter(is_point));
    }
    carry(sk, &points, &|sk: &Sketch, _| c.reading(sk), reads_angle(&c), aim, free)
}

/// Carry a contact to the place `aim` of its curve (#109), or the end of it nearer: its parameter
/// there, and its point on the curve at it — which is what a seed there would have been, a contact
/// with none written starting where the curve is nearest its point.  `None` where the parameter
/// does not move, or the point is not where the curve can be read in its view.
fn along(
    sk: &mut Sketch,
    c: &Constraint,
    aim: f64,
    free: &std::collections::BTreeSet<u32>,
) -> Option<usize> {
    let (at, on, t) = (c.args[0].ent().i(), c.args[1].ent(), c.args[2].param());
    let (a, b) = match on.kind {
        EntKind::Spline => crate::curve::domain(sk, on.i()),
        EntKind::Traced => sk.traced[on.i()].domain()[0].into(),
        // a contact's roll runs on past the interval an envelope or a meshing is read over
        EntKind::Envelope | EntKind::Meshing => (f64::NEG_INFINITY, f64::INFINITY),
        _ => sk.curve_domain(on.i()),
    };
    let aim = aim.clamp(a.min(b), a.max(b));
    // a place tied to an unknown is where the unknown puts it (#75)
    let (of, m, plus) = sk.tied_to(t);
    if !free.contains(&of) || m == 0.0 {
        return None;
    }
    let from: Vec<f64> = sk.places_holding(at, on).find(|h| h.contains(&t)).unwrap_or_default()
        .into_iter().map(|q| sk.params[q as usize].value).collect();
    sk.params[of as usize].value = (aim - plus) / m;
    sk.params[t as usize].value = aim;
    sk.settle_turns();
    // what stands in space is met on the point's own axes
    let world = match on.kind {
        EntKind::Traced => crate::traced::reading(sk, on.i(), [aim, 0.0], crate::traced::Need::Point)
            .map(|r| r.position),
        EntKind::Envelope | EntKind::Meshing => meet_at_roll(sk, c, &from, aim, free),
        // the surface a curve is extruded into: moved across it, as far along it as it stands
        EntKind::Curve if sk.curves[on.i()].extrusion => {
            let b = sk.curve_view(on.i()).map_or(crate::plane::Basis::page(), |v| sk.basis(v));
            let (x, y) = sk.curve_point(on.i(), aim);
            let far = crate::space::dot(crate::space::sub(sk.world_point(at), b.o), b.normal());
            Some(std::array::from_fn(|k| b.o[k] + x * b.u[k] + y * b.v[k] + far * b.normal()[k]))
        }
        _ => None,
    };
    let p = &sk.points[at];
    let to: Option<Vec<f64>> = match on.kind {
        _ if world.is_some() => world.map(|x| own_coords(sk, at, x)),
        EntKind::Traced | EntKind::Envelope | EntKind::Meshing => None,
        _ if p.z.is_some() => None,
        EntKind::Spline => Some(crate::curve::point_at(sk, on.i(), aim)).map(|(x, y)| vec![x, y]),
        _ => Some(sk.curve_point(on.i(), aim)).map(|(x, y)| vec![x, y]),
    };
    if let Some(to) = to.filter(|to| to.iter().all(|x| x.is_finite())) {
        let own = [Some(p.x), Some(p.y), p.z].into_iter().flatten().collect::<Vec<u32>>();
        for (i, v) in own.into_iter().zip(to).filter(|(i, _)| free.contains(i)) {
            sk.params[i as usize].value = v;
        }
        let group = sk.twin_group(at).into_iter().map(|t| (t, sk.lift_of(t))).collect::<Vec<_>>();
        stand(sk, at, &group);
    }
    Some(at)
}

/// The rest of the place of the contact bound `c` is of, on an envelope or a meshing, put where
/// the roll `aim` has it, reached from the place `from` it stood at, and the point there.
fn meet_at_roll(sk: &mut Sketch, c: &Constraint, from: &[f64], aim: f64,
                free: &std::collections::BTreeSet<u32>) -> Option<[f64; 3]> {
    let (at, on) = (c.args[0].ent().i(), c.args[1].ent());
    let place = sk.places_holding(at, on).find(|h| h.contains(&c.args[2].param()))?;
    let (to, x) = crate::constraints::place_at_roll(sk, on, from, sk.world_point(at), aim)?;
    for (q, v) in place.into_iter().zip(to).filter(|(q, _)| free.contains(q)) {
        sk.params[q as usize].value = v;
    }
    Some(x)
}

/// The world point `x` in the coordinates point `at` has: its view's, its chart's or its own.
pub(super) fn own_coords(sk: &Sketch, at: usize, x: [f64; 3]) -> Vec<f64> {
    let p = &sk.points[at];
    match (p.z, p.chart) {
        (None, _) => {
            let (u, v) = sk.on_view_sheet(x, sk.plane_of(at));
            vec![u, v]
        }
        (Some(_), None) => x.to_vec(),
        (Some(_), Some(f)) => {
            let b = sk.basis(f as usize);
            let d = crate::space::sub(x, b.o);
            [b.u, b.v, b.normal()].map(|a| crate::space::dot(d, a)).to_vec()
        }
    }
}

/// Point `q`'s twins (§6.7), each brought to where it is seen in the twin's plane, and every lift
/// among them.
pub(super) fn stand(sk: &mut Sketch, q: usize, group: &[(usize, Option<usize>)]) {
    let at = sk.world_point(q);
    for &(t, lift) in group {
        if t != q {
            let (u, v) = sk.on_view_sheet(at, sk.plane_of(t));
            for (i, x) in sk.own_params(EntRef::point(t)).into_iter().zip([u, v]) {
                sk.params[i as usize].value = x;
            }
        }
        if let Some(k) = lift {
            for (x, v) in sk.lifts[k].x.into_iter().zip(at) {
                sk.params[x as usize].value = v;
            }
        }
    }
}

/// Carry the first of `points` with a coordinate the solve moves to where `reading` (asked of
/// the sketch and that point) reads `aim`, as `across` carries a bound's (`angle`: the reading is
/// an angle, held to the tolerance itself): by Newton steps on the reading alone over its free
/// coordinates, its twins and their lifts brought to where it stands.  The point moved, or `None`
/// where none can be, or the reading will not come round.  A stated orientation's point is carried
/// so too (`orientations::across`).
pub(super) fn carry(
    sk: &mut Sketch,
    points: &[EntRef],
    reading: &dyn Fn(&Sketch, usize) -> Option<f64>,
    angle: bool,
    aim: f64,
    free: &std::collections::BTreeSet<u32>,
) -> Option<usize> {
    let own = |sk: &Sketch, p: EntRef| -> Vec<usize> {
        sk.own_params(p).into_iter().filter(|i| free.contains(i)).map(|i| i as usize).collect()
    };
    let q = points.iter().copied().find(|&p| !own(sk, p).is_empty())?;
    let cols = own(sk, q);
    let read = |sk: &Sketch| reading(sk, q.i());
    // the point's twins (§6.7), each seen where it stands in the twin's plane, and every lift
    // among them, found once
    let group: Vec<(usize, Option<usize>)> =
        sk.twin_group(q.i()).into_iter().map(|t| (t, sk.lift_of(t))).collect();
    let place = |sk: &mut Sketch| stand(sk, q.i(), &group);
    let extent = sk.extent();
    // a length's reading to the drawing's size, an angle's to the tolerance itself
    let (tol, h) = (STEER_TOL * if angle { 1.0 } else { extent }, 1e-7 * extent);
    let mut nudged = false;
    for _ in 0..ACROSS_STEPS {
        let m = read(sk)?;
        if (m - aim).abs() <= tol {
            return Some(q.i());
        }
        let mut g = Vec::with_capacity(cols.len());
        for &i in &cols {
            sk.params[i].value += h;
            place(sk);
            g.push((read(sk).unwrap_or(m) - m) / h);
            sk.params[i].value -= h;
        }
        let gg: f64 = g.iter().map(|x| x * x).sum();
        // where the reading is stationary — a point on a cone's axis, whose angle is alike all
        // round it — the point is nudged off it once, and stepped from there
        if !(gg > STEER_TOL * STEER_TOL) {
            if nudged {
                place(sk);
                return None;
            }
            nudged = true;
            for &i in &cols {
                sk.params[i].value += 1e-3 * extent;
            }
            place(sk);
            continue;
        }
        for (&i, gi) in cols.iter().zip(&g) {
            sk.params[i].value += (aim - m) * gi / gg;
        }
        place(sk);
    }
    read(sk).filter(|m| (m - aim).abs() <= tol).map(|_| q.i())
}

/// How many Newton steps `across` takes the reading: one for an ordinate's, a few for a
/// distance's.
const ACROSS_STEPS: usize = 8;

impl System {
    /// **A bound chooses the root** (§9.6) — the second line, the elaborator having chosen the
    /// seeds' side (`program::elaborate`): read on the solution, and where one does not hold, the
    /// solve is steered to the root where it does, by reflect and re-solve as a traced body's
    /// orientation predicate is (`locus`).  The point the bound measures is carried across its edge
    /// to the mirror of the solution's reading (`Bound::aim`) in the pose the solve started from —
    /// carrying with it every bound steered before, or it would undo them — and the drawing solved
    /// again from there; failing that, from the solution.  Kept only where it solves and the bound
    /// holds; a bound still broken fails the solve (status `BOUND_BROKEN`), since a solver may not
    /// report a solution violating one.  **An orientation the document states is steered alike**
    /// (#157), after the bounds: a point of its triangle carried across the line through the other
    /// two (`orientations::across`), and one still broken fails the solve
    /// (`ORIENTATION_BROKEN`).  A document solve's step (`retry`): a drag keeps the branch it is
    /// on.  Nothing is solved again where every bound and orientation holds, so a drawing with
    /// none, or with all kept, solves to the same bits as before.
    pub(super) fn steer(
        &mut self,
        sk: &mut Sketch,
        opts: SolveOpts,
        mut start: Vec<f64>,
        mut res: SolveResult,
    ) -> SolveResult {
        // each choice once, at most `STEER_ROUNDS` of them: a budget, so a drawing breaking many
        // does not pay a solve for each
        let mut steered: Vec<Choice> = Vec::new();
        let free = movable(sk);
        let origin = start.clone();
        while let Some((choice, aims)) = choices_broken(sk, &free).into_iter().next() {
            if steered.contains(&choice) || steered.len() >= STEER_ROUNDS {
                break;
            }
            steered.push(choice.clone());
            let kept = sk.get_x();
            // each aim, nearest first, from where the solve began and then from the solution
            let attempts = aims.iter().flat_map(|&aim| [(aim, true), (aim, false)]);
            let mut found = None;
            for (aim, from_start) in attempts {
                sk.set_x(if from_start { &start } else { &kept });
                if choice.across(sk, aim, &free).is_none() {
                    continue;
                }
                let crossed = sk.get_x();
                let again = self.solve_unsteered(sk, opts);
                if again.success && choice.holds(sk) {
                    found = Some((again, from_start.then_some(crossed)));
                    break;
                }
            }
            let Some((again, crossed)) = found else {
                sk.set_x(&kept);
                let _ = self.solve_unsteered(sk, opts); // back in step with the pose kept
                break;
            };
            res = again;
            // the next choice steered starts on this one's side too, or it would undo it
            if let Some(crossed) = crossed {
                start = crossed;
            }
        }
        // what crossing one point at a time cannot reach — a line run the other way round, an
        // offset's other hand, where every point of a block moves together, a figure turned over
        // whose stated orientations break together (#904 A13) — the block pass finds by
        // searching each block's roots for the one its bounds and stated orientations say
        // (`Search`), from where the solve began; kept only where it solves and every bound and
        // stated orientation holds
        if !choices_broken(sk, &free).is_empty()
            && opts.blocks != BlockMode::Off
            && self.block_order().blocks.len() >= 2
        {
            let kept = sk.get_x();
            sk.set_x(&origin);
            let mut z = self.z0(sk);
            let (again, _) = self.blocks_then_polish(sk, &mut z, &opts);
            sk.set_x(&self.full_x(&z));
            let again = self.positive(sk, opts, again);
            if again.success && choices_broken(sk, &free).is_empty() {
                res = again;
            } else {
                sk.set_x(&kept);
                self.resync(sk); // back in step with the pose kept
            }
        }
        if let Some(again) = self.led(sk, opts, &origin, &free) {
            res = again;
        }
        // and a bound along a curve is met by what the curve is drawn from, and a limit along a
        // parameter by the drawing's free numbers (#74)
        if choices_broken(sk, &free).is_empty() {
            if let Some(again) = self.banded(sk, opts) {
                res = again;
            }
        }
        if crate::follow::limited() {
            super::ranged::put_all(sk);
            if sk.constraints.iter().any(|c| c.ranged.is_some()) {
                self.resync(sk); // in step with the places put
            }
        }
        // named where it is reported (`Diagnosis::bounds_violated`, `orientations_violated`),
        // not here — every bound, one that steers nothing included
        let broken = if !bounds_hold(sk) {
            Some(BOUND_BROKEN)
        } else if !orientations::orientations_hold(sk) {
            Some(ORIENTATION_BROKEN)
        } else if crate::follow::limited() && !crate::limits::hold(sk) {
            Some(super::LIMIT_BROKEN)
        } else {
            None
        };
        if let Some(status) = broken {
            res.success = false;
            res.status = status;
            res.message = newton::status_message(status).to_string();
        }
        res
    }

    /// **The rest of a figure follows the point a choice carries** (#1056).  A point carried
    /// across alone is brought back by what is tied to it — the corner level with it, still on the
    /// old side — and the block it is solved in may have one root, the choice having been made
    /// where that other corner was.  So where a bound or a stated orientation is broken still, the
    /// points of those broken are stood where each holds (`Choice::led`) and **held there** while
    /// the drawing is solved as near as it comes, and then let go and solved from what that came
    /// to: from where the solve began, then from its solution.  Kept only where it solves and
    /// every choice holds; `None`, the drawing as it stood, where none does or none was broken.
    fn led(
        &mut self,
        sk: &mut Sketch,
        opts: SolveOpts,
        origin: &[f64],
        free: &std::collections::BTreeSet<u32>,
    ) -> Option<SolveResult> {
        let choices: Vec<Choice> = choices_broken(sk, free).into_iter().map(|(c, _)| c).collect();
        if choices.is_empty() {
            return None;
        }
        let kept = sk.get_x();
        for from in [origin, &kept] {
            for nth in 0..AIMS {
                let mut held = sk.clone();
                held.set_x(from);
                let Some(points) = choices.iter().map(|c| c.led(&mut held, nth, free))
                    .collect::<Option<Vec<usize>>>()
                else {
                    continue;
                };
                let stood: Vec<usize> =
                    points.into_iter().flat_map(|q| held.twin_group(q)).collect();
                for t in stood {
                    let lift = held.lift_of(t).map(|k| held.lifts[k].x);
                    for i in held.own_params(EntRef::point(t)).into_iter()
                        .chain(lift.into_iter().flatten()) {
                        held.params[i as usize].fixed = true;
                    }
                }
                let mut apart = System::new(&held);
                std::mem::swap(&mut apart.rootless, &mut self.rootless);
                let _ = apart.solve_unsteered(&mut held, opts);
                self.searched += apart.searched;
                std::mem::swap(&mut apart.rootless, &mut self.rootless);
                sk.set_x(&held.get_x());
                let again = self.solve_unsteered(sk, opts);
                if again.success && choices_broken(sk, free).is_empty() {
                    return Some(again);
                }
            }
        }
        sk.set_x(&kept);
        self.resync(sk); // back in step with the pose kept
        None
    }
}
