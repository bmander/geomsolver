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
    let e = Eqs {tool:read.brep,path:ctx.swept.path,a:surface,w:a.w,roll,inset:0.};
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
