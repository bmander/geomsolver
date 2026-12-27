//! Lower envelope of the pair curves. A competing minimum can take
//! over in the interior of a perfectly regular witness face. In that
//! case walking to the rim of that face gives the wrong end.
use super::*;

pub(super) struct Arc {
    pub steps: Vec<Step>,
    pub ends: [End;2],
    pub closed: bool,
}

/// Solve both systems at the same (u,s). Restrict Newton to this step
/// of the trace. Another intersection of the same two carriers is not
/// the switch that bracketed the change.
fn switch(ctx: &Tracing,f: (usize,usize),a: &Step,b: &Step,other: &Burial) -> Option<(Step,Step)> {
    let (read,roll,tol) = (ctx.read,ctx.roll,ctx.tol);
    let surface = &ctx.candidates[f.0].faces()[f.1].surface;
    let e = Eqs {tool:read.brep,path:ctx.swept.path,a:surface,w:a.w,roll};
    let len = distance(a.x,b.x);
    let inside = ctx.frame(f).0;
    let mut found = None;
    let mut best = f64::INFINITY;
    for (w,x) in witnesses_of(other,read,roll) {
        let mut z = b.z[..2].to_vec();
        z.extend(x);
        if trivial((ctx.own)(f.0,f.1),w,&z,read,roll) { continue }
        let next = Eqs {w,..e};
        let Some((za,zb,p)) = junction(&e,&a.z,&next,&z,tol) else { continue };
        let via = distance(a.x,p)+distance(p,b.x);
        if via > 1.1*len+tol || via >= best { continue }
        if within(&next,&zb,inside,read).is_some() || within(&e,&za,inside,read).is_some() { continue }
        if trivial((ctx.own)(f.0,f.1),w,&zb,read,roll) { continue }
        if w == a.w && (instant(w,&zb)-instant(a.w,&za)).abs() <= STEP*(roll[1]-roll[0]).abs() { continue }
        best = via;
        found = Some((Step {w:a.w,z:za,x:p},Step {w,z:zb,x:p}));
    }
    found
}

/// A change in visibility brackets a simultaneous zero. A return to
/// the other branch starts at that very same vertex, with its own foot.
pub(super) fn visible(ctx: &Tracing,f: (usize,usize),arc: Arc,eps: f64,starts: &mut Vec<Step>)
    -> Result<Vec<Arc>,Unbuilt> {
    let mut depth = Depth::default();
    let under = arc.steps.iter().map(|s| {
        ctx.depth(&mut depth,f,[s.z[0],s.z[1]],eps,32)
            .map(|w| w.filter(|b| b.depth < -eps))
    }).collect::<Result<Vec<_>,_>>()?;
    if under.iter().all(Option::is_none) { return Ok(vec![arc]) }
    let mut out = Vec::new();
    let mut steps = Vec::new();
    let mut start = arc.ends[0];
    for (i,s) in arc.steps.iter().enumerate() {
        if i > 0 && under[i-1].is_some() != under[i].is_some() {
            let prev = &arc.steps[i-1];
            let (on,off,other) = match (&under[i-1],&under[i]) {
                (Some(b),None) => (s,prev,b),
                (None,Some(b)) => (prev,s,b),
                _ => unreachable!(),
            };
            if let Some((old,new)) = switch(ctx,f,on,off,other) {
                steps.push(old);
                starts.push(new);
            } else {
                // At a limiting contact the two systems can have a
                // common tangent. Keep the bracket for the reduced
                // distance trace, never make a chord across it.
                if under[i].is_none() { steps.push(prev.clone()) } else { steps.push(s.clone()) }
            }
            if under[i].is_some() {
                out.push(Arc {steps:std::mem::take(&mut steps),ends:[start,End::Witness],closed:false});
            } else { start = End::Witness }
        }
        if under[i].is_none() { steps.push(s.clone()) }
    }
    if !steps.is_empty() { out.push(Arc {steps,ends:[start,arc.ends[1]],closed:false}) }
    Ok(out)
}

/// **Arcs of one cut that run over each other made one** (#1121): two traces of a cut from seeds of
/// their own, each seen from where its own witness was, can end inside one another, so neither
/// holds the other whole and both would be laid along the stretch between. Where the last point of
/// one is on the other and the other's first is on it, the one is run on by the rest of the other.
pub(super) fn united(base: &Eqs,arcs: &mut Vec<(Partner,Arc)>,size: f64,tol: f64) {
    // (the step of `to` that `s` comes after along it, where `s` is on it: the cut itself read
    // between the two steps about it, square to them in the sheet's parameters)
    let on = |s: &Step,to: &[Step]| -> Option<usize> {
        to.windows(2).position(|w| {
            let (a,b) = (&w[0],&w[1]);
            if a.w != s.w || b.w != s.w || !on_cut(&[a.x,b.x],s.x,size) { return false }
            let d = [b.z[0]-a.z[0],b.z[1]-a.z[1]];
            let l = d[0]*d[0]+d[1]*d[1];
            let f = ((s.z[0]-a.z[0])*d[0]+(s.z[1]-a.z[1])*d[1])/l;
            if !(0. ..=1.).contains(&f) { return false }
            let from: Vec<f64> = a.z.iter().zip(&b.z).map(|(a,b)| a+(b-a)*f).collect();
            let at = [from[0],from[1]];
            let pin = |z: &[f64]| {
                let mut row = vec![0.;z.len()];
                (row[0],row[1]) = (d[0],d[1]);
                vec![((z[0]-at[0])*d[0]+(z[1]-at[1])*d[1],row)]
            };
            pull(&Eqs {w:a.w,..*base},from,tol,&pin).is_some_and(|(_,x)| distance(x,s.x) <= crate::tolerant::ON_CURVE*tol)
        })
    };
    let turned = |a: &Arc| Arc {steps:a.steps.iter().rev().cloned().collect(),ends:[a.ends[1],a.ends[0]],closed:false};
    let joined = |x: &Arc,y: &Arc| -> Option<Arc> {
        if x.closed || y.closed { return None }
        for x in [x,&turned(x)] { for y in [y,&turned(y)] {
            // (two ending at one point, where the cut leaves its sheet's fold or one witness gives
            // way to the next, are two cuts of one end: only a stretch traced twice is one)
            if distance(x.steps.last()?.x,y.steps[0].x) <= crate::tolerant::ON_CURVE*tol { continue }
            let Some(j) = on(x.steps.last()?,&y.steps) else { continue };
            if on(&y.steps[0],&x.steps).is_none() || on(y.steps.last()?,&x.steps).is_some() { continue }
            let mut steps = x.steps.clone();
            steps.extend_from_slice(&y.steps[j+1..]);
            steps.dedup_by(|b,a| distance(a.x,b.x) <= 1e-3*tol);
            return Some(Arc {steps,ends:[x.ends[0],y.ends[1]],closed:false})
        } }
        None
    };
    let mut i = 0;
    while i < arcs.len() {
        let one = (i+1..arcs.len()).filter(|&j| arcs[i].0 == arcs[j].0)
            .find_map(|j| Some((j,joined(&arcs[i].1,&arcs[j].1)?)));
        match one { Some((j,a)) => { arcs[i].1 = a; arcs.remove(j); } None => i += 1 }
    }
}
