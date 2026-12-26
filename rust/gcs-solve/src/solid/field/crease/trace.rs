//! Following one crease: pinning a point onto two operands' zero sets, the corner three meet at,
//! where a third takes the boundary over, and the predictor-corrector walk between.
#[allow(unused_imports)]
use crate::fmath::Det;
use super::{Crease,CreaseOptions,CreaseSource,End,LEAST_DIHEDRAL,OperandId,Reading,P};
use super::graph::{meets,Segments};
use crate::space::{closest_on_segment,segment_distance};
use crate::space::{dot,cross,norm,distance,lerp};
use crate::roots::{bisect,newton_onto};

/// Pull `p` onto both operands' zero sets (`roots::newton_onto`: each step the least move that
/// satisfies both linearised, no step longer than `limit`). The operands' contact times follow the
/// point. The point and both readings, or `None` where the two surfaces are tangent or Newton does
/// not settle.
pub(super) fn pin<S: CreaseSource + ?Sized>(field: &S,p: P,operands: &mut [OperandId;2],tolerance: f64,limit: f64)
    -> Option<(P,Reading,Reading)> {
    let mut last = None;
    let p = newton_onto(p,limit,|p| {
        let o = super::accuracy(tolerance);
        let ra = field.read_operand(p,operands[0],o)?;
        let rb = field.read_operand(p,operands[1],o)?;
        operands[0] = operands[0].at_time(ra.time());
        operands[1] = operands[1].at_time(rb.time());
        let at = [(ra.gradient,ra.value),(rb.gradient,rb.value)];
        last = Some((ra,rb));
        Some(at)
    },|at| at.iter().all(|r| r.1.abs() <= tolerance))?;
    last.map(|(ra,rb)| (p,ra,rb))
}

/// Pull `p` onto three operands' zero sets at once (`roots::newton_onto`, a 3 × 3 solve), no step
/// longer than `limit`: a corner of the material. `None` where they do not meet in a point.
fn corner<S: CreaseSource + ?Sized>(field: &S,p: P,operands: &mut [OperandId;3],tolerance: f64,limit: f64) -> Option<P> {
    if !operands[2].differs(operands[0],0.) || !operands[2].differs(operands[1],0.) { return None; }
    newton_onto(p,limit,|p| {
        let o = super::accuracy(tolerance);
        let mut at = [([0.;3],0.);3];
        for k in 0..3 {
            let r = field.read_operand(p,operands[k],o)?;
            operands[k] = operands[k].at_time(r.time());
            at[k] = (r.gradient,r.value);
        }
        Some(at)
    },|at| at.iter().all(|r| r.1.abs() <= tolerance))
}

/// Whether `p` is on the material's boundary: the whole field reads zero there, to the tolerance.
pub(super) fn on_boundary<S: CreaseSource + ?Sized>(field: &S,p: P,tolerance: f64) -> bool {
    // read to the tolerance, not the hundredth of it a pin needs: the test allows four
    field.read(p,tolerance).value.abs() <= 4.*tolerance
}

/// Whether `p`, pinned onto two operands' carriers, is a point of their crease: on the material's
/// boundary, and each operand's own leaf — trimmed, not its piece's whole carrier — reading zero
/// there too. A carrier runs on past its piece, and the boundary goes on elsewhere (a tip face
/// the cutter is nowhere near reads zero everywhere): neither alone says the two meet at `p`.
///
/// Nor do the two together, of a sweep whose tool slides along one of its own faces: the last pose's
/// side face reads zero across the whole of the cap it stands on, material on both sides of it (#1401).
/// So for a sweep both must shape the boundary at `p` (`shapes`), given the two readings there.
fn on_crease<S: CreaseSource + ?Sized>(field: &S,p: P,ops: &[OperandId;2],at: [&Reading;2],options: &CreaseOptions) -> bool {
    on_boundary(field,p,options.tolerance) && ops.iter().all(|op| active(field,p,*op,options.tolerance).is_ok())
        && (ops.iter().all(|op| op.time().is_none()) || shapes(field,p,at,options))
}

/// The moves from a crease along one of its two faces and off the other: the first off `at[0]`'s
/// surface by one and along `at[1]`'s, the second the other way about. `None` where they are tangent.
fn apart(at: [&Reading;2]) -> Option<[P;2]> {
    let (a,b) = (at[0].gradient,at[1].gradient);
    let (aa,ab,bb) = (dot(a,a),dot(a,b),dot(b,b));
    let d = aa*bb-ab*ab;
    if !(d > LEAST_DIHEDRAL.dsin().dpowi(2)*aa*bb) { return None; }
    Some([std::array::from_fn(|i| (bb*a[i]-ab*b[i])/d),std::array::from_fn(|i| (aa*b[i]-ab*a[i])/d)])
}

/// Whether both operands' surfaces are the material's boundary on some side of `p`: where a crease
/// is, moving along either surface keeps to the boundary one way — off the other operand's material
/// where the two add up to a groove, into it where they meet in an edge — and a surface the boundary
/// takes no part of keeps to it neither way.
fn shapes<S: CreaseSource + ?Sized>(field: &S,p: P,at: [&Reading;2],options: &CreaseOptions) -> bool {
    // tangent, there is no telling them apart
    let Some(moves) = apart(at) else { return true };
    // far enough that the tolerance is nothing to it, near enough that a surface's bend is not either;
    // a hundredth of that is how far a face may be seen to run on under another before it is one
    let far = (1e-3*options.step).max(1e3*options.tolerance);
    moves.iter().all(|m| [1.,-1.].iter().any(|s| {
        let x = std::array::from_fn(|i| p[i]+s*far*m[i]);
        field.read(x,options.tolerance).value.abs() <= 1e-2*far
    }))
}

/// Whether an operand's leaf is active at `p` — reads zero there as the field sees it (a leaf of a
/// sweep's tool through the whole tool), and decides that reading. Its reading either way.
fn active<S: CreaseSource + ?Sized>(field: &S,p: P,op: OperandId,tolerance: f64) -> Result<Reading,Option<Reading>> {
    let o = super::accuracy(tolerance);
    let named = |r: Reading| Reading {operand:r.operand.map(|x| field.generator(p,x,o)),..r};
    // an edge of a tool generates the surface only while its two pieces hold the sweep together
    if op.and().is_some() {
        let r = field.read_operand(p,op,o).ok_or(None)?;
        if r.operand.is_none_or(|x| x.and() != op.and()) { return Err(Some(named(r))); }
    }
    let r = field.read_operand(p,op.whole(),o).map(named).ok_or(None)?;
    if r.value.abs() <= 4.*tolerance && r.operand.is_some_and(|o| o.same_leaf(&op)) { Ok(r) } else { Err(Some(r)) }
}

/// The whole field's reading at `p`, naming the operand that generates the surface there.
fn read<S: CreaseSource + ?Sized>(field: &S,p: P,tolerance: f64) -> Reading {
    let o = super::accuracy(tolerance);
    let r = field.read(p,o);
    Reading {operand:r.operand.map(|op| field.generator(p,op,o)),..r}
}

/// Contact times of one operand this near are one contact, found twice: no hand-off.
const SAME_TIME: f64 = 1e-6;

/// The point between `p`, on the crease, and `q`, pinned onto both operands' carriers past it,
/// where the crease leaves them: bisected along the chord, each trial pinned onto both, to
/// `tolerance`. That point with its operands; each followed leaf's own deciding piece just past it,
/// where that is another piece; and the reading of the operand that took over there: where one of
/// the two leaves has gone inactive (its piece's carrier runs on past the piece), that leaf's own
/// deciding piece and contact time; otherwise what decides the whole field.
fn takeover<S: CreaseSource + ?Sized>(field: &S,p: P,ops: [OperandId;2],q: P,options: &CreaseOptions)
    -> (P,[OperandId;2],[Option<OperandId>;2],Reading) {
    let (mut on,mut on_ops,mut off) = (p,ops,q);
    let length = distance(p,q);
    // to a ten-thousandth of the step: a corner there is then found by Newton on all three
    // (`corner`), and a hand-off or an unpinned end is as good to that as to the tolerance
    bisect(0.,1.,|lo,hi| 0.5*(lo+hi),|lo,hi| (hi-lo)*length > options.tolerance.max(1e-4*options.step),|mid| {
        let mut trial = on_ops;
        match pin(field,lerp(p,q,mid),&mut trial,options.tolerance,length) {
            Some((x,ra,rb)) if on_crease(field,x,&trial,[&ra,&rb],options) => { on = x; on_ops = trial; true }
            Some((x,..)) => { off = x; false }
            None => false,
        }
    });
    let past = on_ops.map(|op| active(field,off,op,options.tolerance));
    let inactive = past.iter().find_map(|r| r.err().flatten());
    let reading = inactive.unwrap_or_else(|| read(field,off,options.tolerance));
    let own = std::array::from_fn(|k| past[k].map_or_else(|r| r,Some).and_then(|r| r.operand)
        .filter(|n| n.same_leaf(&on_ops[k]) && n.differs(on_ops[k],SAME_TIME)));
    (on,on_ops,own,reading)
}

/// Follow the crease of two operands through `start`, both ways, while it stays on the material's
/// boundary. `None` when `start` cannot be pinned onto it.
/// A trace stops where it walks onto a crease in `existing` (`End::Met`), ending on that crease: at
/// its end where it is near one, which joins the two into one chain of curves, and otherwise at the
/// nearest point of it, which `creases` then splits the other at. Without it a crease one trace left
/// early and another seed started again is traced twice over the stretch they share.
/// `index` holds `existing`'s segments (`Segments`).
pub(super) fn trace<S: CreaseSource + ?Sized>(field: &S,start: P,operands: [OperandId;2],options: &CreaseOptions,existing: &[Crease],
                                              index: &Segments) -> Option<Crease> {
    let mut first = operands;
    let (p0,ra,rb) = pin(field,start,&mut first,options.tolerance,options.step)?;
    if !on_crease(field,p0,&first,[&ra,&rb],options) { return None; }
    let tangent0 = cross(ra.gradient,rb.gradient);
    // Two operands meeting tangentially — a sweep's envelope running on into the tool at a roll
    // limit — leave the surface smooth there: no crease to keep.
    if !(norm(tangent0) > LEAST_DIHEDRAL.dsin()*norm(ra.gradient)*norm(rb.gradient)) { return None; }
    let mut halves: [Vec<P>;2] = [Vec::new(),Vec::new()];
    let mut ends = [End::Budget;2];
    // this trace's own path so far, side by side from the start, by where it lies (#996): a walk
    // back onto it is a loop gone round again
    let mut walk = Segments::new(options.step);
    'direction: for (side,sign) in [(0usize,1f64),(1,-1.)] {
        let (mut p,mut ops,mut tangent) = (p0,first,tangent0.map(|x| x*sign/norm(tangent0)));
        let mut step = options.step;
        let mut walked = 0.;
        // Hand-offs since the last step: a crease is followed across pieces that meet
        // tangentially, but not round and round between them.
        let mut handed = 0;
        ends[side] = loop {
            if halves[0].len()+halves[1].len() >= options.max_points { break End::Budget; }
            // Predictor along the tangent, corrector back onto both; a turn sharper than a
            // fifth of a radian, or a corrector that fails, halves the step.
            let mut next = None;
            for _ in 0..6 {
                let guess: P = std::array::from_fn(|k| p[k]+step*tangent[k]);
                let mut trial = ops;
                if let Some((q,qa,qb)) = pin(field,guess,&mut trial,options.tolerance,step) {
                    let t = cross(qa.gradient,qb.gradient);
                    let n = norm(t);
                    if n > 0. {
                        let t = t.map(|x| x/n);
                        let t = if dot(t,tangent) < 0. { t.map(|x| -x) } else { t };
                        // an edge of a tool its two pieces no longer hold together is no longer the
                        // surface followed, whichever way what is left turns
                        let left = (0..2).any(|k| trial[k].and().is_some()
                            && [&qa,&qb][k].operand.is_none_or(|o| o.and() != trial[k].and()));
                        if (left || dot(t,tangent) > (0.2f64).dcos()) && distance(q,p) > 0.25*step {
                            next = Some((q,trial,t,qa,qb));
                            break;
                        }
                    }
                }
                step *= 0.5;
            }
            let Some((q,trial,t,qa,qb)) = next else { break End::Lost };
            // steps shrunk to nothing: the crease comes to nothing here, and is followed no nearer
            if distance(q,p) < 1e-4*options.step { break End::Lost; }
            if distance(q,options.centre) > options.radius { break End::Ball; }
            // Both ends on the crease do not make the step one: a crease can run on across a gap
            // the material leaves between them (a blank's edge across a narrow tooth space), so the
            // crease is pinned at the step's middle too, and a middle off it is where it left.
            let middle = {
                let mut ops = trial;
                pin(field,lerp(p,q,0.5),&mut ops,options.tolerance,distance(p,q)).map(|(m,a,b)| (m,ops,a,b))
            };
            let left = match middle {
                Some((m,ops,a,b)) if !on_crease(field,m,&ops,[&a,&b],options) => Some(m),
                _ => (!on_crease(field,q,&trial,[&qa,&qb],options)).then_some(q),
            };
            if let Some(q) = left {
                // A third operand has taken the boundary over, at `at`.
                let (at,at_ops,own,reading) = takeover(field,p,ops,q,options);
                // a reading naming no operand (its sweep's pose could not be read) says nothing
                // of what took over
                let Some(third) = reading.operand else { break End::Lost };
                let o = super::accuracy(options.tolerance);
                // It continues one being followed without a corner — the next piece of a tool's
                // profile, tangent to the last, or another contact time on one smooth sheet — so
                // the crease goes on along it from there: `next`, read at `at`, continues the
                // operand `k` of those followed it is tangent to.
                let followed = at_ops.map(|op| field.read_operand(at,op,o));
                // where the crease would be a little past `at`, its two operands as `ops`: on it there
                let runs_on = |mut ops: [OperandId;2]| {
                    let x = std::array::from_fn(|i| at[i]+1e-2*options.step*tangent[i]);
                    pin(field,x,&mut ops,options.tolerance,options.step)
                        .is_some_and(|(x,ra,rb)| on_crease(field,x,&ops,[&ra,&rb],options))
                };
                let continues = |next: OperandId,ks: &[usize]| {
                    let h = field.read_operand(at,next,o)?;
                    let tangent = |r: Reading| dot(r.gradient,h.gradient) > 0.
                        && norm(cross(r.gradient,h.gradient))
                            <= LEAST_DIHEDRAL.dsin()*norm(r.gradient)*norm(h.gradient);
                    ks.iter().copied()
                        .find(|&k| next.differs(at_ops[k],SAME_TIME) && followed[k].is_some_and(tangent))
                        .map(|k| (k,next,h))
                };
                // Where two leaves' faces lie on one another (a boss drawn on its plate's plane,
                // its base on the plate's face) the whole field may name either past `at`, and
                // the one it names may face the other way: so a followed leaf's own next piece
                // continues it as well, or the crease would stop there coming one way and run on
                // going the other (#780 R1).
                let next = continues(third,&[0,1])
                    .or_else(|| (0..2).find_map(|k| continues(own[k]?,&[k])));
                let carries = |&(k,next,h): &(usize,OperandId,Reading)| {
                    let mut ops = at_ops;
                    ops[k] = next.at_time(h.time());
                    runs_on(ops)
                };
                // (a surface at no contact time is the one the reading names, followed as it stands)
                let swept = at_ops.iter().any(|o| o.time().is_some());
                let on = if !swept { next } else { next.filter(carries)
                    .or_else(|| (0..2).find_map(|k| continues(own[k]?,&[k]).filter(carries))) };
                // What a sweep reads on the crease's own two faces may be one of them, where another
                // contact is what carries it on or ends it: a ring's rim where the roll's end meets its start,
                // read as the cap it runs round.  So the field is asked a little past it as well, off
                // both faces each way.
                let beside: Vec<OperandId> = if on.is_some() || !swept { Vec::new() } else {
                    let far = 1e-2*options.step;
                    let moves = match (&followed[0],&followed[1]) { (Some(a),Some(b)) => apart([a,b]),_ => None };
                    moves.iter().flat_map(|m| [(1.,-1.),(-1.,1.),(-1.,-1.),(1.,1.)].map(|(a,b)|
                        std::array::from_fn(|i| at[i]+far*(tangent[i]+a*m[0][i]+b*m[1][i]))))
                        .filter_map(|x| read(field,x,options.tolerance).operand)
                        .filter(|o| at_ops.iter().all(|k| o.differs(*k,SAME_TIME))).collect()
                };
                let on = on.or_else(|| beside.iter().find_map(|&o| continues(o,&[0,1]).filter(carries)));
                // Otherwise the three meet at a corner of the material, which ends the crease.
                let ends = |third: OperandId| {
                    let mut three = [at_ops[0],at_ops[1],third];
                    corner(field,at,&mut three,options.tolerance,step)
                        .filter(|&c| distance(c,at) <= step && on_boundary(field,c,options.tolerance)).map(|c| (c,third))
                };
                let met = if on.is_some() { None } else { ends(third).or_else(|| beside.iter().find_map(|&o| ends(o))) };
                // (with no corner either, a surface tangent there is followed though the crease is not
                // seen to run on along it: a piece shorter than was looked past)
                if let Some((k,next,h)) = on.or(next.filter(|_| met.is_none())) {
                    if handed >= 2 { break End::Handoffs; }
                    handed += 1;
                    // where it is handed on may be a corner others end at, or its own first side does
                    // (#961: a boss's foot ran on past its corner over the way it had come)
                    if let Some((k,x)) = meets(existing,index,at,0.25*options.step) {
                        halves[side].push(x);
                        break End::Met(k);
                    }
                    if let Some(x) = looped(&walk,side,&halves,p0,at,options.step) {
                        halves[side].push(x);
                        break End::Looped;
                    }
                    if distance(at,p) > options.tolerance {
                        walk.add_segment(side,halves[side].len(),p,at);
                        halves[side].push(at);
                        walked += distance(at,p);
                        p = at;
                    }
                    ops = at_ops;
                    ops[k] = next.at_time(h.time());
                    continue;
                }
                match met {
                    Some((c,third)) => {
                        if distance(c,p) > options.tolerance { halves[side].push(c); }
                        break End::Corner(third);
                    }
                    None => {
                        if distance(at,p) > options.tolerance { halves[side].push(at); }
                        break End::Unpinned(third);
                    }
                }
            }
            walked += distance(q,p);
            // Back at the start, having gone somewhere: a closed crease, the other way not needed.
            if side == 0 && walked > 3.*options.step && distance(q,p0) < 1.5*options.step {
                ends = [End::Closed;2];
                break 'direction;
            }
            if let Some((k,x)) = meets(existing,index,q,0.25*options.step) {
                halves[side].push(x);
                break End::Met(k);
            }
            // back onto its own path, short of the last few steps: what it was handed on to is a
            // loop it has gone round, and going round again finds nothing more.  It ends where it
            // came back, a point its path then has twice
            if let Some(x) = looped(&walk,side,&halves,p0,q,options.step) {
                halves[side].push(x);
                break End::Looped;
            }
            let n = halves[side].len();
            walk.add_segment(side,n,if n == 0 { p0 } else { halves[side][n-1] },q);
            halves[side].push(q);
            (p,ops,tangent) = (q,trial,t);
            step = (step*1.5).min(options.step);
            handed = 0;
        };
    }
    let closed = ends[0] == End::Closed;
    let [ahead,behind] = halves;
    let mut points: Vec<P> = behind.into_iter().rev().collect();
    points.push(p0);
    points.extend(ahead);
    if closed { points.push(p0); }
    Some(Crease {points,closed,operands:first,ends:[ends[1],ends[0]]})
}

/// **Where a walk comes back onto its own path** (#996): the point of `halves` (each side of a
/// trace, from `start`; segment `j` from point `j − 1`, the start for the first) nearest `q` where
/// that is within a quarter of a step, read in `walk`, the path's segments by where they lie — but
/// for the last few of the side walked, and the last step's length of it, which `q` has only just
/// left (where a crease comes to nothing the steps shrink, and more than a few are near: taken for
/// a loop, the walk went back over itself there, #961).  `None` where it has not.
/// On the second side it may be the first it comes to, round a loop the first side left at a corner
/// this one does not see: a corner coming one way and a hand-off going the other (#961).  It ends
/// there at the first side's end where that is no more than a step back, else it would run past the
/// corner by what is left of its step.
fn looped(walk: &Segments,side: usize,halves: &[Vec<P>;2],start: P,q: P,step: f64) -> Option<P> {
    const RECENT: usize = 4;
    let at = |k: usize,j: usize| if j == 0 { start } else { halves[k][j-1] };
    let gone = halves[side].len();
    // the segments of this side a step's length back along it, or further
    let mut back = distance(q,at(side,gone));
    let left = (1..gone).rev().find(|&j| { back += distance(at(side,j),at(side,j+1)); back >= step }).unwrap_or(0);
    let (k,j) = walk.near(q).filter(|&(k,j)| if k == side { j+RECENT < gone && j < left } else { gone > RECENT })
        .map(|(k,j)| ((k,j),segment_distance(q,at(k,j),halves[k][j])))
        .filter(|&(_,d)| d < 0.25*step)
        .min_by(|a,b| a.1.total_cmp(&b.1).then(a.0.cmp(&b.0)))?.0;
    match halves[k].last() {
        Some(&end) if k != side && distance(q,end) <= step => Some(end),
        _ => Some(closest_on_segment(q,at(k,j),halves[k][j])),
    }
}
