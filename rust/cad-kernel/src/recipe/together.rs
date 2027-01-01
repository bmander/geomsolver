//! **A body's operands that stand clear of one another are applied at once** (#1916): a plate's row
//! of holes in one arrangement, not one for each. Every Boolean reads the whole boundary of each
//! face it meets, and a drilled plate's top holds the rim of every hole cut before, so a hole at a
//! time read the first hole's rim again for every other.
//!
//! What comes of it is what each in its turn would have made, to the bit: the faces and their
//! names, their loops, edges and vertices and the order of them all. So a run is taken together only
//! where one step can have no part in another (`Apart::run`), and what is made is numbered as the
//! steps would have numbered it (`combined`). Where any of that does not hold, or the Boolean of
//! them all is refused, there is no answer here and the operands are applied one after another,
//! whose refusal is the one said.
use std::borrow::Cow;
use crate::boolean::{combined_parts,overlap,Known,Op};
use crate::flush::{flushed_within,tubes_flushed,FLUSH};
use crate::geom::{Box3,Surface,widen};
use crate::ssi::{resting_within,Ssi};
use crate::tolerant::Tol;
use crate::topo::{Brep,EdgeCurve,FaceId,FaceSource};
use crate::util::bvh::{Bounds,Bvh};

/// Operands waiting to be applied in their order, and which of them stand clear of one another.
pub(super) struct Apart {
    floor: f64,
    boxes: Vec<Box3>,
    /// the last operand before each one that it does not stand clear of
    before: Vec<Option<usize>>,
}

/// How far apart two solids stand, or a solid and an edge, for no reach of a Boolean at `tol` to hold
/// both: the farthest a face is read of another (`Arrangement::near`), each having been moved flush
/// with what it stands by (`flush::FLUSH`).
fn clear(tol: Tol) -> f64 { tol.on_meeting(0.)+4.*FLUSH*tol.length() }

/// How many times an edge is halved to tell it from an operand's box: a sixty-fourth of a circle
/// stands within a thousandth of its radius of its own box.
const HALVED: usize = 6;

fn tree(boxes: impl Iterator<Item=Box3>) -> Bvh<3> { Bvh::new(boxes.map(|(lo,hi)| Bounds {lo,hi})) }

/// The items of `t` standing within `reach` of `b`.
fn near(t: &Bvh<3>,b: &Box3,reach: f64) -> Vec<usize> {
    let mut found = Vec::new();
    t.query(|x| overlap(b,&(x.lo,x.hi),reach),|i| found.push(i));
    found
}

impl Apart {
    pub(super) fn of(solid: &Brep,operands: &[&Brep],floor: f64) -> Apart {
        let boxes: Vec<Box3> = operands.iter().map(|o| o.bounds()).collect();
        if boxes.len() < 2 { return Apart {floor,before:vec![None;boxes.len()],boxes} }
        // (to the tolerance of the largest any of them could be combined to)
        let mut whole = solid.bounds();
        for b in &boxes { widen(&mut whole,*b); }
        let reach = clear(Tol::of_size(crate::util::space::distance(whole.0,whole.1),floor));
        let t = tree(boxes.iter().copied());
        let before = boxes.iter().enumerate().map(|(i,b)| near(&t,b,reach).into_iter().filter(|&j| j < i).max()).collect();
        Apart {floor,boxes,before}
    }

    /// **The operands from `at` on that can be applied to `solid` together**, each as its own step
    /// would read it (moved flush with the solid, `flush`): none where only the first can. Each
    /// - stands clear of the others, and of every edge of the solid, so it cuts no edge another cuts
    ///   and parts no face but by a hole in it;
    /// - is bounded by planes, cylinders, cones and spheres, and meets every face of the solid it
    ///   stands near in a closed form of the two surfaces alone: none is traced, from the faces' boxes
    ///   and the curves traced before it;
    /// - leaves the solid the size it was, so that every step is made to one tolerance.
    pub(super) fn run<'o>(&self,solid: &Brep,operand: &dyn Fn(usize) -> &'o Brep,op: Op,at: usize) -> Vec<Cow<'o,Brep>> {
        let mut run = Vec::new();
        if op == Op::Common || at+1 >= self.boxes.len() || self.before[at+1] == Some(at) { return run }
        let size = solid.size();
        let tol = Tol::of_size(size,self.floor);
        let (reach,whole) = (clear(tol),solid.bounds());
        let edge = |i: usize,t: [f64;2]| match &solid.edges()[i].curve {
            EdgeCurve::Curve(c) => { let ((lo,hi),off) = (c.bounds(t),solid.edges()[i].tol()); (lo.map(|x| x-off),hi.map(|x| x+off)) }
            EdgeCurve::Degenerate => { let p = solid[solid.edges()[i].v[0]].p; (p,p) }
        };
        let edges = tree((0..solid.edges().len()).map(|i| edge(i,solid.edges()[i].t)));
        // (a hole down a boss stands in the box of the boss's rim, and clear of the rim)
        let beside = |i: usize,b: &Box3| {
            let mut spans = vec![(solid.edges()[i].t,0)];
            while let Some((t,halved)) = spans.pop() {
                if !overlap(b,&edge(i,t),reach) { continue }
                if halved == HALVED || matches!(solid.edges()[i].curve,EdgeCurve::Degenerate) { return true }
                let m = 0.5*(t[0]+t[1]);
                spans.extend([([t[0],m],halved+1),([m,t[1]],halved+1)]);
            }
            false
        };
        let faces: Vec<Box3> = solid.faces().iter().map(|f| solid.face_bounds(f)).collect();
        let faces = tree(faces.into_iter());
        let closed = |f: usize,o: &Brep| o.faces().iter()
            .all(|g| !matches!(resting_within(&solid.faces()[f].surface,&g.surface,tol).0,Ssi::Traced));
        for i in at..self.boxes.len() {
            if self.before[i].is_some_and(|j| j >= at) { break }
            let (o,b) = (operand(i),&self.boxes[i]);
            let plain = o.given().is_empty() && o.faces().iter().all(|f| matches!(f.surface,
                Surface::Plane(_) | Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..)));
            let sized = Tol::of_size(size.max(o.size()),self.floor) == tol
                && (op == Op::Cut || (0..3).all(|k| whole.0[k] <= b.0[k] && b.1[k] <= whole.1[k]));
            if !plain || !sized || near(&edges,b,reach).into_iter().any(|e| beside(e,b))
                || !near(&faces,b,reach).into_iter().all(|f| closed(f,o)) { break }
            // each moved onto the solid alone: the others stand farther off than either reaches
            let (ours,tubed) = tubes_flushed(solid,o,tol);
            if ours.is_some() { break }
            let flush = flushed_within(solid,tubed.as_ref().unwrap_or(o),tol);
            run.push(flush.or(tubed).map_or(Cow::Borrowed(o),Cow::Owned));
        }
        if run.len() < 2 { run.clear() }
        run
    }
}

/// `solid` combined with a `run` of operands (`Apart::run`) in one Boolean, as `boolean::combined_written`
/// one after another would leave it; none where the run is, where the Boolean is refused, or where the
/// steps would have numbered what it made in another order.
pub(super) fn combined(solid: &Brep,known: Option<&Known>,run: &[Cow<'_,Brep>],op: Op,floor: f64,written: bool) -> Option<(Brep,Known)> {
    let (first,rest) = run.split_first()?;
    let mut parts = vec![0];
    let mut tool = (**first).clone().edit();
    for o in rest { parts.push(tool.faces().len()); tool.join(o); }
    let tool = tool.finish();
    // (a try refused spends nothing of a build's budget: the steps are counted as they are made)
    let meter = crate::util::meter::current();
    let mark = meter.as_ref().map(|m| m.mark());
    let made = combined_parts(solid,known,&tool,parts.clone(),op,Tol::of_size(solid.size(),floor),written).ok()
        .and_then(|(b,k)| Some((numbered(b,solid.faces().len(),&parts)?,k)));
    if let (None,Some(m),Some(mark)) = (&made,&meter,&mark) { m.restore(mark) }
    made
}

/// `b`, made of a solid of `ours` faces and of the operands whose first faces are `parts` at once,
/// numbered as a step for each would have: each step's edges after those before it, its vertices in the
/// order its edges reach them, and each face's source the last step's. The faces stand in that order
/// already where every face of the solid is left as one; none where it is not.
fn numbered(b: Brep,ours: usize,parts: &[usize]) -> Option<Brep> {
    let last = parts.len()-1;
    let mut step = Vec::with_capacity(b.faces().len());
    let mut whole = 0;
    for h in b.history() {
        match *h {
            FaceSource::From {operand:0,face} if face.index() == whole => { whole += 1; step.push(0); }
            FaceSource::From {operand:1,face} => step.push(parts.partition_point(|&p| p <= face.index())),
            _ => return None,
        }
    }
    if whole != ours { return None }
    let mut rank = vec![0;b.edges().len()];
    for (f,&s) in b.faces().iter().zip(&step) { for c in f.loops.iter().flatten() { let r = &mut rank[c.edge.index()]; *r = s.max(*r); } }
    let history = b.history().iter().zip(&step).enumerate().map(|(i,(h,&s))| match *h {
        FaceSource::From {face,..} if s == last+1 => FaceSource::From {operand:1,face:FaceId::new(face.index()-parts[last])},
        _ => FaceSource::From {operand:0,face:FaceId::new(i)},
    }).collect();
    Some(b.ranked(&rank).sourced(history))
}
