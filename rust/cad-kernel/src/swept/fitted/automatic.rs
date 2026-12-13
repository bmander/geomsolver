//! Choose a section fit only for motions with a bounded, directly
//! evaluable field. The caller's length tolerance limits the sampled
//! envelope residual. Topology and recognition always use the kernel's
//! much smaller working tolerance.
use super::{Tool,interval,sampled,stations,field};
use crate::swept::{arranged::patches,closed::{Unbuilt,BUDGET},strips::thread::Thread};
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
    let Ok(roll) = interval(roll,tol,eps) else { return Ok(None) };
    let spacing = tol;
    // The blank fixes a cut's domain. An uncut tool can have very
    // loose support boxes, so test the actual swept extent below.
    if blank.is_some_and(|b| sites(b.bounds(),spacing) > MAX_CELLS || !b.closed()) || !tool.closed() { return Ok(None) }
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
                if blank.is_none() && (2.*h/spacing).powi(3) > MAX_CELLS {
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
                validate(&b,bounds,&|p| within(p,&check),tol,eps)?;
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
            validate(&b,bounds,&|p| within(p,&|p,h| finer.depth(p,h)),tol,eps)?;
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

// The five checks used to construct a patch do not see its seams.
// Read every vertex, seam midpoint and a separate interior point on
// every patch against a second time grid, then check both directions
// of membership away from the accuracy band. In particular an omitted
// region cannot be detected by sampling just the returned boundary.
fn validate(b: &Brep,(lo,hi): Box3,field: &(dyn Fn(V)->f64+Sync),tol: f64,eps: f64) -> Result<(),Unbuilt> {
    let vertices = b.vertices();
    let edges = b.edges();
    let n = vertices.len()+edges.len()+b.faces().len();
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
                b.faces()[i-vertices.len()-edges.len()].surface.point([1./3.,2./3.])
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
