//! Resolution-controlled swept solids. A posed tool has a negative
//! field inside. Its sweep takes the minimum over time, and a cut
//! takes max(blank, -sweep) before arranging any sections.
//!
//! The field only needs the correct sign and a useful scale near zero.
//! Section spacing controls sampling, not a certified distance to the
//! exact envelope. Automatic selection also checks the requested accuracy.
pub(super) mod automatic;
use super::{arranged::patches,closed::Unbuilt,member::Solid,strips::thread::Thread};
use crate::geom::{Frame,Surface,Box3};
use crate::topo::Brep;
use crate::trajectory::{Pose,Trajectory};
use crate::util::interval::Interval;
use crate::util::space::{distance,norm,sub,scale,add,dot};
use crate::V;
use std::sync::OnceLock;

/// Fit one connected swept boundary at a maximum section spacing in
/// model units. Both roll directions describe the same set. Features
/// narrower than a section or a time step can be rounded or missed.
/// `tol` checks the constructed B-rep, independently of the resolution.
pub fn fitted(tool: &Brep,path: &Trajectory,roll: [f64;2],spacing: f64,tol: f64) -> Result<Brep,Unbuilt> {
    sweep(None,tool,path,roll,spacing,tol)
}

/// Fit the remainder of a blank cut by a moving tool. Both the blank
/// and the cut are fitted. As for [fitted], a disconnected boundary
/// (including a fully enclosed void) is refused.
pub fn fitted_cut(blank: &Brep,tool: &Brep,path: &Trajectory,roll: [f64;2],spacing: f64,tol: f64) -> Result<Brep,Unbuilt> {
    sweep(Some(blank),tool,path,roll,spacing,tol)
}

pub(super) fn interval([a,b]: [f64;2],spacing: f64,tol: f64) -> Result<[f64;2],Unbuilt> {
    if !(spacing.is_finite() && spacing > tol && tol > 0.) {
        return Err(Unbuilt::failed("a fitted sweep needs positive tolerance and larger section spacing"))
    }
    if !(a != b && (b-a).is_finite()) { return Err(Unbuilt::failed("a fitted sweep needs a finite nonempty roll")) }
    Ok([a.min(b),a.max(b)])
}

pub(super) fn build(field: &(dyn Fn(V)->f64+Sync),bounds: Box3,spacing: f64,tol: f64) -> Result<Brep,Unbuilt> {
    refine(field,bounds,spacing,tol,None,|_| true)
}

// An explicit fit has the grid limit in patches::fitted. Automatic
// selection can impose a smaller budget and insert one low-cost retry
// before the same four refinements.
fn refine(field: &(dyn Fn(V)->f64+Sync),bounds: Box3,spacing: f64,tol: f64,
    retry: Option<f64>,mut allowed: impl FnMut(f64)->bool) -> Result<Brep,Unbuilt> {
    let finer = std::iter::successors(Some(spacing),|d| Some(d*0.9)).skip(1).take(4);
    let mut error = Unbuilt::failed("sweep sections outside the trial budget");
    for d in std::iter::once(spacing).chain(retry).chain(finer) {
        if d <= tol || !allowed(d) { break }
        match patches::fitted(field,bounds,d,tol) {
            Ok(b) => return Ok(b),
            Err(e) => {
                crate::util::meter::go_on()?;
                if crate::debug() { eprintln!("sweep sections declined at {d}: {}",e.msg) }
                error = e.into();
            }
        }
    }
    Err(error)
}

// The prepared evaluator is shared by all spatial queries and retries.
// The generic solid reads analytic half-spaces where admitted, otherwise
// its nearest triangle and pseudo-normal with winding at ambiguous sites.
enum Tool {
    Ball(V,f64),
    Ring(Frame,f64,f64),
    Other(Box<Solid>),
}

impl Tool {
    fn new(b: &Brep,d: f64) -> Result<Self,Unbuilt> {
        if let [face] = b.faces() {
            if !face.reversed && b.closed() {
                match face.surface {
                    Surface::Sphere(f,r) => return Ok(Self::Ball(f.o,r)),
                    Surface::Torus(f,r,h) => return Ok(Self::Ring(f,r,h)),
                    _ => {}
                }
            }
        }
        let solid = Solid::new(b,d/100.,1.)?;
        if solid.sag > d/16. { return Err(Unbuilt::failed("tool distance too coarse for sweep sections")) }
        Ok(Self::Other(Box::new(solid)))
    }

    #[inline]
    fn value(&self,p: V) -> f64 {
        match self {
            Self::Ball(c,r) => distance(p,*c)-r,
            Self::Ring(f,r,h) => {
                let [x,y,z] = f.local(p);
                let a = (x*x+y*y).sqrt()-r;
                (a*a+z*z).sqrt()-h
            }
            Self::Other(s) => {
                let (d,inside) = s.signed_near(p);
                if inside { -d } else { d }
            }
        }
    }
}

// max(x, -depth) = -min(-x, depth). A bounded search can
// discard every interval above -x when cutting from stock.
fn field(stock: Option<&Tool>,spacing: f64,p: V,depth: &dyn Fn(V,f64)->f64) -> f64 {
    if let Some(s) = stock {
        let x = s.value(p);
        if x > spacing { x } else { x.max(-depth(p,-x)) }
    } else { depth(p,f64::INFINITY) }
}

fn sweep(blank: Option<&Brep>,tool: &Brep,path: &Trajectory,roll: [f64;2],spacing: f64,tol: f64) -> Result<Brep,Unbuilt> {
    let roll = interval(roll,spacing,tol)?;
    let (path,roll) = path.unpaced(roll)?;
    let roll = interval(roll,spacing,tol)?;
    let stock = blank.map(|b| Tool::new(b,spacing)).transpose()?;
    let arrange = |bounds,depth: &(dyn Fn(V,f64)->f64+Sync)| {
        build(&|p| field(stock.as_ref(),spacing,p,depth),blank.map_or(bounds,Brep::bounds),spacing,tol)
    };
    if let Some(thread) = Thread::read(tool,path,roll,tol) {
        return arrange(thread.bounds(),&|p,limit| thread.depth(p,limit))
    }
    let shape = Tool::new(tool,spacing)?;
    // A sphere under a slide sweeps a capsule, with the minimising
    // instant given by projection on the centre segment.
    if let Tool::Ball(c,r) = &shape {
        if path.screw().is_some_and(|s| s.is_slide()) {
            let [a,b] = roll.map(|t| path.pose(t).map(|m| m.point(*c)));
            let (a,b) = (a?,b?);
            let v = sub(b,a);
            let l = dot(v,v);
            let bounds = ([0,1,2].map(|i| a[i].min(b[i])-r),[0,1,2].map(|i| a[i].max(b[i])+r));
            return arrange(bounds,&|p,_| {
                let t = if l > 0. { (dot(v,sub(p,a))/l).clamp(0.,1.) } else { 0. };
                distance(p,add(a,scale(v,t)))-r
            })
        }
    }
    let mut runs = Vec::new();
    let mut bounds = crate::geom::EMPTY;
    stations(path,roll,tool.bounds(),spacing,&mut bounds,&mut runs)?;
    if runs.is_empty() { return Err(Unbuilt::failed("no motion over sweep roll")) }
    let failed = OnceLock::new();
    let result = arrange(bounds,&|p,limit| sampled(&shape,&runs,p,limit,spacing,&failed));
    if let Some(e) = failed.into_inner() { return Err(e.into()) }
    result
}

// A failed intermediate pose invalidates the result, even if another
// pose already suffices to give a finite minimum.
fn sampled(shape: &Tool,runs: &[Run<'_>],p: V,limit: f64,spacing: f64,failed: &OnceLock<crate::KernelError>) -> f64 {
    let mut best = limit;
    for (path,samples,step) in runs {
        let at = |(_,inv): (f64,Pose)| shape.value(inv.point(p));
        let eval = |t: f64| match path.pose(t) {
            Ok(m) => at((t,m.inverse())),
            Err(e) => { let _ = failed.set(e); f64::NAN }
        };
        // For true signed distance the motion of the boundary
        // bounds the change of the field. Clip only outside a
        // band wider than a grid edge. A crossing on that edge
        // still sees both endpoint distances in full.
        let bound = match shape {
            Tool::Ball(..) | Tool::Ring(..) => step.map(|d| (best.min(2.*spacing),d)),
            Tool::Other(_) => None,
        };
        best = best.min(minimum(samples,|s| s.0,at,eval,bound));
    }
    best
}

type Run<'a> = (&'a Trajectory,Vec<(f64,Pose)>,Option<f64>);

/// Include every piece endpoint, even for pieces shorter than a
/// neighbouring time step. The maximum speed over a box is bounded by
/// the maximum over its eight corners since velocity is affine in x.
/// Use the trajectory enclosure when available. For a path supplied
/// only by evaluation the speed estimate itself is sampled.
fn stations<'a>(path: &'a Trajectory,[a,b]: [f64;2],(lo,hi): Box3,d: f64,bounds: &mut Box3,runs: &mut Vec<Run<'a>>) -> Result<(),Unbuilt> {
    if let Trajectory::Pieces(pieces) = path {
        let parts = pieces.pieces();
        if parts.first().is_none_or(|p| a < p.over[0]) || b > parts.last().unwrap().over[1] {
            return Err(Unbuilt::failed("sweep roll extends beyond motion pieces"))
        }
        for part in parts {
            let (s,t) = (a.max(part.over[0]),b.min(part.over[1]));
            if s < t { stations(&part.path,[s,t],(lo,hi),d,bounds,runs)? }
        }
        return Ok(())
    }
    let corners: [V;8] = std::array::from_fn(|j| [0,1,2].map(|k| if j>>k&1 == 0 { lo[k] } else { hi[k] }));
    let span = |l,h| Interval::new(l,h).map_err(|_| Unbuilt::failed("invalid sweep extent"));
    let [x,y,z] = [0,1,2].map(|i| span(lo[i],hi[i]));
    let (speed,enclosed) = match path.point_jet_bound_over([x?,y?,z?],span(a,b)?,true) {
        Ok(j) => (j[0],true),
        Err(_) => {
            let mut v = 0_f64;
            for i in 0..=128 {
                let m = path.at(if i == 128 { b } else { a+(b-a)*(i as f64/128.) })?;
                for q in corners { v = v.max(norm(m.velocity(q))) }
            }
            (v,false)
        }
    };
    let n = (((b-a)*speed/d).ceil() as usize).max(8);
    if n > 4096 { return Err(Unbuilt::failed("sweep motion exceeds the section budget")) }
    let pad = speed*(b-a)/(2.*n as f64);
    let mut poses = Vec::with_capacity(n+1);
    for i in 0..=n {
        let t = if i == n { b } else { a+(b-a)*(i as f64/n as f64) };
        let m = path.pose(t)?;
        poses.push((t,m.inverse()));
        for q in corners {
            let p = m.point(q);
            for k in 0..3 {
                bounds.0[k] = bounds.0[k].min(p[k]-pad);
                bounds.1[k] = bounds.1[k].max(p[k]+pad);
            }
        }
    }
    let step = enclosed.then(|| {
        let dt = poses.windows(2).map(|w| w[1].0-w[0].0).fold(0.,f64::max);
        speed*dt
    });
    runs.push((path,poses,step));
    Ok(())
}

/// Bracket local minima including the end poses. The stationary
/// samples can use cached transforms. Polish on the original path.
pub(super) fn minimum<T: Copy>(samples: &[T],time: impl Fn(T)->f64,at: impl Fn(T)->f64,eval: impl Fn(f64)->f64,bound: Option<(f64,f64)>) -> f64 {
    const GOLDEN: f64 = 0.3819660112501051;
    let mut left = f64::INFINITY;
    let mut mid = at(samples[0]);
    let (limit,step) = bound.unwrap_or((f64::INFINITY,f64::INFINITY));
    let mut best = mid.min(limit);
    let mut i = 1;
    while i < samples.len() {
        // mid bounds the next k steps below by mid - k*step.
        // Resume one station early, keeping the left neighbour
        // needed to bracket even a minimum between stations.
        if mid > best+3.*step {
            let k = ((mid-best)/step).floor() as usize;
            if k > samples.len()-i { break }
            i += k-1;
            left = at(samples[i-2]);
            mid = at(samples[i-1]);
            best = best.min(mid);
        }
        let sample = samples[i];
        let right = at(sample);
        best = best.min(right);
        let end = i == samples.len()-1 && right < mid;
        if end || (mid <= left && mid <= right && (mid < left || mid < right)) {
            // Include kinks (two simultaneously active constraints)
            // as well as smooth stationary points.
            let mut a = time(samples[if end { i-1 } else { i.saturating_sub(2) }]);
            let mut b = time(sample);
            let mut l = a+GOLDEN*(b-a);
            let mut h = b-GOLDEN*(b-a);
            let (mut fl,mut fh) = (eval(l),eval(h));
            for _ in 0..23 {
                if fl < fh {
                    b=h; h=l; fh=fl;
                    l = a+GOLDEN*(b-a); fl=eval(l);
                } else {
                    a=l; l=h; fl=fh;
                    h = b-GOLDEN*(b-a); fh=eval(h);
                }
            }
            best = best.min(fl).min(fh);
        }
        left = mid;
        mid = right;
        i += 1;
    }
    best
}
