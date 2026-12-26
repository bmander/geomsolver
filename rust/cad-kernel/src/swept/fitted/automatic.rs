//! Choose a spiral, polyhedral sweep or grid fit only for motions with a bounded, directly
//! evaluable field. The caller's length tolerance limits the sampled
//! envelope residual. Topology and recognition always use the kernel's
//! much smaller working tolerance.
use crate::util::fmath::Det;
use super::{Tool,interval,sampled,stations,field};
use crate::swept::{arranged::patches,closed::{Unbuilt,BUDGET},member::band::orbit::BandSweep,strips::thread::Thread};
use crate::{V,geom::{self,Box3,Surface},topo::Brep,trajectory::Trajectory};
use crate::util::{meter::{self,Stage},par};
use crate::query::{Located,Place};
use std::sync::OnceLock;

// Cap each grid and, for a thread, the total across retries. A modelling
// tolerance of a few ulps must never trigger a large allocation.
const MAX_CELLS: f64 = 500_000.;

fn sites((lo,hi): Box3,d: f64) -> f64 {
    (0..3).map(|i| ((hi[i]-lo[i])/d).ceil()+4.).product::<f64>()
}

pub(in crate::swept) fn turns(path: &Trajectory) -> bool {
    matches!(path,Trajectory::Relative {source,observer} if
        source.screw().is_some_and(|s| s.is_turn()) && observer.screw().is_some_and(|s| s.is_turn()))
}

/// None declines the trial. The caller then uses its original solver,
/// including its typed refusal and witness if that solver cannot build.
pub(in crate::swept) fn select(blank: Option<&Brep>,tool: &Brep,path: &Trajectory,roll: [f64;2],bar: f64,tol: f64)
    -> Result<Option<Brep>,Unbuilt> {
    if !turns(path) || !(bar.is_finite() && bar > 0.) { return Ok(None) }
    let eps = geom::tolerance(blank.unwrap_or(tool).size()).min(geom::tolerance(tool.size()));
    // Native polyhedral contact shells, including two-pose trims, are independent of fit spacing.
    if blank.is_none() && tol>=eps && tol.is_finite() && (roll[1]-roll[0]).is_finite() {
        let span = [roll[0].min(roll[1]),roll[0].max(roll[1])];
        if let Some(b) = crate::swept::arranged::rounded::native(tool,path,span,eps) { return Ok(Some(b)) }
    }
    let Ok(roll) = interval(roll,tol,eps) else { return Ok(None) };
    let spacing = tol;
    // The blank fixes a cut's domain. An uncut tool can have very
    // loose support boxes, so test the actual swept extent below.
    if blank.is_some_and(|b| sites(b.bounds(),spacing) > MAX_CELLS || !b.closed()) || !tool.closed() { return Ok(None) }
    if blank.is_none() {
        if let Some(b) = crate::swept::arranged::rounded::build(tool,path,roll,tol,eps) { return Ok(Some(b)) }
        meter::go_on()?;
    }
    let thread = if tool.faces().len() == 1 { None } else {
        let Some(t) = Thread::read(tool,path,roll,eps) else { return Ok(None) };
        // Periodic cuts can keep one trimmed copy of the contact
        // surfaces and repeat it around the blank. Try at modelling
        // precision even when the caller permits a coarse section fit.
        if let Some(stock) = blank {
            let working = geom::tolerance(stock.size()).min(tol);
            match crate::swept::closed::smooth_built(tool,path,roll,bar,working,blank) {
                Ok(Some(cut)) => return Ok(Some(cut)),
                Ok(None) => {}
                Err(e @ Unbuilt::Budget {..}) => return Err(e),
                Err(e) => {
                    meter::go_on()?;
                    if crate::debug() { eprintln!("swept: periodic contact trim declined ({e:?}), trying sections") }
                }
            }
        } else if let Some(sweep) = spiral(&t,tool,path,roll,tol,eps)? {
            return Ok(Some(sweep))
        }
        Some(t)
    };
    let attempt = || -> Result<Brep,Unbuilt> {
        let stock = blank.map(|b| Tool::new(b,spacing.min(100.*bar))).transpose()?;
        let within = |p: V,depth: &dyn Fn(V,f64)->f64| field(stock.as_ref(),spacing,p,depth);
        if let [face] = tool.faces() {
            if let Surface::Torus(_,r,h) = face.surface {
                if face.reversed || spacing > h/2. || spacing > (r-h)/2. {
                    return Err(Unbuilt::failed("torus too thin for sweep sections"))
                }
                // Even a single pose contains a ball of radius h.
                if blank.is_none() && (2.*h/spacing).dpowi(3) > MAX_CELLS {
                    return Err(Unbuilt::failed("torus outside the section budget"))
                }
                let shape = Tool::new(tool,spacing)?;
                let mut bounds = geom::EMPTY;
                let mut runs = Vec::new();
                stations(path,roll,tool.bounds(),spacing,&mut bounds,&mut runs)?;
                let bounds = blank.map_or(bounds,Brep::bounds);
                if sites(bounds,spacing) > MAX_CELLS || runs.iter().any(|r| r.2.is_none()) {
                    return Err(Unbuilt::failed("torus outside the section budget"))
                }
                let failed = OnceLock::new();
                let depth = |p,h| sampled(&shape,&runs,p,h,spacing,&failed);
                let b = patches::fitted(&|p| within(p,&depth),bounds,spacing,eps)?;
                let mut finer = Vec::new();
                let mut extent = geom::EMPTY;
                stations(path,roll,tool.bounds(),spacing/2.,&mut extent,&mut finer)?;
                let check = |p,h| sampled(&shape,&finer,p,h,spacing,&failed);
                validate(&b,bounds,&|p| within(p,&check),tol,eps,1)?;
                if let Some(e) = failed.into_inner() { return Err(e.into()) }
                return Ok(b)
            }
        }
        if let Some(thread) = thread {
            let bounds = blank.map_or_else(|| thread.bounds(),Brep::bounds);
            if spacing > thread.feature()/4. || sites(bounds,spacing) > MAX_CELLS {
                return Err(Unbuilt::failed("thread outside the section budget"))
            }
            // A crest grazing a grid line can leave an isolated shell.
            // Move the far side by one cell before growing the grid by
            // a full refinement. Never discard a disconnected component.
            let (lo,hi) = bounds;
            let longest = (0..3).map(|i| (hi[i]-lo[i])/spacing).fold(0.,f64::max).ceil();
            let retry = (longest > 10.).then(|| spacing-spacing/longest);
            let mut remaining = 2.*MAX_CELLS;
            let b = super::refine(&|p| within(p,&|p,h| thread.depth(p,h)),bounds,spacing,eps,retry,|d| {
                let n = sites(bounds,d);
                remaining -= n;
                n <= MAX_CELLS && remaining >= 0.
            })?;
            let finer = thread.refined();
            validate(&b,bounds,&|p| within(p,&|p,h| finer.depth(p,h)),tol,eps,1)?;
            return Ok(b)
        }
        Err(Unbuilt::failed("no bounded section field"))
    };
    match attempt() {
        Ok(b) => {
            if crate::debug() { eprintln!("swept: selected checked sections at {spacing}") }
            Ok(Some(b))
        }
        Err(e @ Unbuilt::Budget {..}) => Err(e),
        Err(e) => {
            meter::go_on()?;
            if crate::debug() { eprintln!("swept: sections declined ({e:?}), using the contact sheets") }
            Ok(None)
        }
    }
}

// The orbit compiler resolves a thread around a common bore as long
// spline strips. A coarse permitted residual should not set the knot
// spacing. Aim for 500 deflections across the tooth depth and bound
// the automatic trial at twice that resolution. Explicit BandSweep
// callers can request a finer approximation.
fn spiral(thread: &Thread,tool: &Brep,path: &Trajectory,roll: [f64;2],tol: f64,eps: f64)
    -> Result<Option<Brep>,Unbuilt> {
    let target = thread.feature()/500.;
    if !(target > eps && tol >= 0.5*target) { return Ok(None) }
    let Ok(orbit) = BandSweep::new(tool,path,roll) else { return Ok(None) };
    if !meter::tick(Stage::Judge) { meter::go_on()? }
    let deflection = tol.min(target);
    let attempt = || -> Result<Brep,Unbuilt> {
        let b = orbit.brep(deflection)?;
        // compile_sections checks the shell and local fits. Independently
        // evaluate the original moving tool to catch missing material or
        // buried sheets, including overlaps between neighbouring turns.
        let finer = thread.refined();
        validate(&b,thread.bounds(),&|p| finer.depth(p,f64::INFINITY),
            tol.min(10.*deflection),eps,8)?;
        Ok(b)
    };
    match attempt() {
        Ok(b) => {
            if crate::debug() { eprintln!("swept: selected checked spiral at {deflection}") }
            Ok(Some(b))
        }
        Err(e @ Unbuilt::Budget {..}) => Err(e),
        Err(e) => {
            meter::go_on()?;
            if crate::debug() { eprintln!("swept: spiral declined ({e:?}), trying sections") }
            Ok(None)
        }
    }
}

// Read every vertex, seam midpoint and independent interior samples
// on each fitted sheet against the reference field, then check both directions
// of membership away from the accuracy band. In particular an omitted
// region cannot be detected by sampling just the returned boundary.
pub(in crate::swept) fn validate(b: &Brep,(lo,hi): Box3,field: &(dyn Fn(V)->f64+Sync),tol: f64,eps: f64,across: usize) -> Result<(),Unbuilt> {
    let vertices = b.vertices();
    let edges = b.edges();
    // A fitted grid face is one small patch. A spiral face spans
    // many knots, so sample its interior in both directions.
    let per_face = across*across;
    // Analytic caps use trimmed angular and length coordinates. Their
    // support is checked over the roll during construction. Only the
    // fitted sheets have the unit-square domain sampled below.
    let sheets: Vec<_> = b.faces().iter().filter(|f| matches!(f.surface,Surface::BSpline(..))).collect();
    let n = vertices.len()+edges.len()+sheets.len()*per_face;
    const GRID: usize = 8;
    let work = (n+GRID.pow(3)) as u64;
    if work > BUDGET.0[Stage::Judge as usize] {
        return Err(Unbuilt::failed("section validation outside the trial budget"))
    }
    if !meter::charge(Stage::Judge,work,|| (lo,"checking a sweep fit".into())) {
        meter::go_on()?;
    }
    let errors = par::indices(n,|i| {
        let p = if i < vertices.len() { vertices[i].point() }
            else if let Some(edge) = edges.get(i-vertices.len()) {
                edge.point(0.5*(edge.t[0]+edge.t[1]),vertices)
            } else {
                let j = i-vertices.len()-edges.len();
                let u = ((j%across) as f64+1./3.)/across as f64;
                let v = ((j%per_face/across) as f64+2./3.)/across as f64;
                sheets[j/per_face].surface.point([u,v])
            };
        field(p).abs()
    });
    let peak = errors.iter().copied().fold(0.,f64::max);
    let rms = (errors.iter().map(|e| e*e).sum::<f64>()/n as f64).sqrt();
    if crate::timing() { eprintln!("swept: checked section residual rms {rms}, peak {peak}, tolerance {tol}") }
    if !(peak <= tol && rms <= tol/10.) { return Err(Unbuilt::failed("section accuracy exceeded")) }
    let solid = Located::new(b,eps);
    let mut rng = crate::util::rng::Rng::new(0x5ee7);
    let points: Vec<V> = (0..GRID.pow(3)).map(|i| {
        let cell = [i%GRID,i/GRID%GRID,i/GRID/GRID];
        std::array::from_fn(|k| lo[k]+(hi[k]-lo[k])*(cell[k] as f64+rng.uniform(0.15,0.85))/GRID as f64)
    }).collect();
    let checks = par::map(&points,|&p| {
        let d = field(p);
        d.is_finite() && (d.abs() <= tol || solid.solid_place(p) == if d < 0. { Place::In } else { Place::Out })
    });
    if checks.contains(&false) { return Err(Unbuilt::failed("section membership disagrees")) }
    Ok(())
}
