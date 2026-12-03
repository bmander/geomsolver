//! **A thread hobbing a wheel: each tool point touches once, in closed form** (brep-bench's worm
//! wheel): the candidates of the sweep of a tool a screw carries onto itself — a worm's thread, its
//! section a closed loop of generators screwed about its axis and cut off square to it at its ends
//! — turned about that axis while it is seen from a turn, over a roll after which both stand as
//! they began.
//!
//! **The thread's turn is a slide.** Turning a thread by `φ` about its axis moves it as sliding it
//! by `−kφ` along the axis does (`k` its rise a radian): the screw carries the endless thread `T∞`
//! onto itself. So wherever its ends play no part, the worm turning at `ρ` and advancing at `α`
//! sweeps what `T∞` slid at `δ = α − kρ` does, and the motion seen from the observer's turn `O` is
//! `M(t) = O(t)⁻¹ · slide(t δ)`: a rack's against the blank it cuts. Under it the velocity of the
//! tool point `x` is affine in the roll, `V_t(x) = V₀(x) + t (V₁(x) − V₀(x))`, so `n · V_t(x)`
//! has one root (`generating`'s chart, a line in the roll): **every point of a face touches the
//! sweep's boundary at one instant**, read from two twists, and the face's generated sheet is
//! `G(x) = M(t(x)) x` — exact at every point, with nothing traced and no root sought.
//!
//! - **A face** of `T∞` (a generator screwed) generates the sheet `G(u, φ)` over the generator's
//!   run `u` and the screw's turn `φ`.
//! - **A convex edge** (a corner of the section screwed) bounds the sweep between the instants its
//!   two faces touch at its point, `n₁ · V` and `n₂ · V` of opposite signs there: its fan is the
//!   point carried over them, `F(φ, λ) = M((1 − λ) t₁ + λ t₂) e(φ)`, meeting each face's sheet
//!   along that face's rail, tangent there.
//!
//! **One rack tooth cuts one tooth space**: the screw's next turn is `T∞` slid by its lead `L`, so
//! `G(u, φ + 2π) = O(L/δ) · G(u, φ)`, the same sheet turned on by one pitch of the wheel. The
//! section's elements at one turn `φ` are one tooth of the rack, read over the one window of `φ`
//! whose sheets reach the blank (`Reach`) in each period, and every copy is that one turned. The
//! elements reaching the blank, in the section's order, are one candidate: their sheets fitted on
//! one grid along them — the observer's slices, which the turn and the slide keep, where they chart
//! the sheets (`Slices`), else `φ` — each rail between two of them one curve, so the candidate is
//! closed along its rails by construction and no meeting between its faces is sought (the trim
//! meets no two faces of one candidate). Where one copy's turns about the observer's axis within the reach span less
//! than a pitch, by `CLEAR` of it either way, its sector holds it alone (`Sector`): the caller
//! trims that one copy within the sector and patterns what it cuts, the copies being the turn's.
//!
//! **Where it holds, and what it asks.** The thread's faces screws of one line and rise, its ends
//! planes square to its axis (`Thread::read`); the motion a turn (or a screw) about that line seen
//! from a turn, the roll whole turns of the observer and whole leads of the slide, so the sweep is
//! the endless motion's (`Rack::read`); and the ends of the thread clear of the blank's reach,
//! read in closed form: the cylinder about the thread's axis holding it meets the reach — a
//! cylinder about the observer's axis, square to it, or the ring of it past a hole (a face gear's,
//! the worm lying over its face) — in one stretch along the thread's axis or two, each within the
//! thread's length or wholly past an end (`Thread::ends_clear`). A point of the endless thread is
//! then the thread's where the slide has carried it, at the instant it touches, between the ends
//! (`Rack::exists`); a sheet's point that is not is no point of the sweep, and is not read as
//! reaching. Any other is not this road's (`None`), and the general road is asked. Each run of
//! elements reaching the reach has its own window of turns, the shortest arc of the period holding
//! the turns at which one of them reaches; over it every point of each face of the run touches at
//! an instant, `n · V` changing over the roll the same way across the face, and each fan's two
//! faces' `n · V` change the same way, so the fan lies between their instants (`touching`): a run
//! that breaks either is refused by name, at a witness. A concave edge in the reach (the sheets of
//! its two faces crossing, not meeting along a rail) and a whole section reaching it are refused by
//! name; a sheet that folds within the reach is left to the trim's membership and the judge, which
//! refuse it.
//!
//! **What the face gear asks beyond it** (brep-bench's helicon, the same worm over a ring's face):
//! three premises fail there, where the worm wheel holds them.
//! - *Each point touches once.* The worm's crest has its normal square to the worm's axis, so
//!   `n · V_t = −ω n_y (x + δt)`: it touches where the slid crest stands at x = 0 (the plane
//!   through the gear's axis, in the bore) — and along its lowest line, where `n_y = 0`, `n · V`
//!   vanishes at every instant: that line slides along itself and sweeps a plane, each tooth
//!   space's flat floor at z = −2.5 (a fifth of the ring a hair above it). The road reads such
//!   points as reaching nothing; there they make a face.
//! - *Every face point touches at an instant of the window.* A flank has points whose normal is
//!   square to the motion's change over the roll; they touch at no instant, the sheet running off
//!   along the endless roll (`touching` refuses the helicon there).
//! - *A fan lies between its faces' instants.* Across those points the crest corner's fan lies on
//!   the two rays outside them.
//!
//! Charted by the thread's stations (rows by where along the thread's axis the contact is, which
//! the reach bounds) the flank's sheets are bounded and single-valued on each branch, the fans run
//! between the turns where their faces' `n · V` change sign, and the crest's lowest line is the
//! crest's row at every station, its sheet the floor. But the stations do not chart the worm
//! wheel: its crest touches at the one station x = 0 over its whole face (its sheet the wheel's
//! toroidal throat), which only the turn charts. So neither chart is the other's special case: the
//! general statement charts each element over whichever of the two its contact is a graph over
//! (the turn for a crest at one station; the station for a flank, a fan, and a line touching at
//! every instant), the elements meeting along rails read in both. Not built.

use crate::KernelError;
use crate::geom::{off_axis,Carry,Curve,Rigid,Surface};
use crate::nurbs::{interpolate,BSpline,Net};
use crate::topo::Brep;
use crate::trajectory::{Screw,Trajectory,Twist};
use crate::util::space::{cross,distance,dot,norm,scale,sub,unit};
use super::closed::Unbuilt;
use super::trim::Reach;
use crate::util::fmath::Det;
use std::collections::BTreeMap;
use std::f64::consts::{PI,TAU};

type V = [f64;3];

/// A generator of the thread's section: its curve, run from `t[0]` to `t[1]` the way the section's
/// loop goes, and the sign that turns `X_u × X_φ` outward.
#[derive(Clone,Debug)]
struct Generator { curve: Curve,t: [f64;2],sign: f64 }

/// **A tool a screw carries onto itself, cut off at its ends** (`read`): the screw's line (through
/// `centre` along the unit `axis`) and its `rise` along the axis a radian of turn; its section's
/// generators in the order its loop runs, corner to corner; the span of its ends along the axis
/// from `centre`; and how far it reaches from the axis.
#[derive(Clone,Debug)]
pub(crate) struct Thread { centre: V,axis: V,rise: f64,generators: Vec<Generator>,ends: [f64;2],reach: f64 }

impl Thread {
    /// **The thread `tool` is, read from its B-rep**: every face either a screw's sheet of one
    /// generator (`Surface::Blend` under `Carry::Screw`), all on one line at one rise, or a plane
    /// square to that line (an end); the generators joined end to end into one closed loop, the
    /// thread's section. None for any other tool.
    pub(crate) fn read(tool: &Brep) -> Option<Thread> {
        // (every face a screw's sheet or a plane, read before the tool's size is: K2 asks this of
        // every tool it is given)
        if !tool.faces.iter().all(|f| match &f.surface {
            Surface::Blend(_,b) => matches!(b.carry,Carry::Screw {..}),
            s => matches!(s,Surface::Plane(_)),
        }) { return None }
        let eps = 1e-9*(1.+tool.size());
        let mut screw: Option<(V,V,f64)> = None;
        let mut found: Vec<Generator> = Vec::new();
        let mut caps: Vec<(V,V)> = Vec::new();
        for f in &tool.faces {
            match &f.surface {
                Surface::Blend(_,b) => {
                    let Carry::Screw {center,axis,angle,advance} = b.carry else { return None };
                    if angle == 0. || advance == 0. { return None }
                    // (an axis the other way round turns the angle and the advance both: the rise a
                    // radian along the axis the same)
                    let (a,rise) = (unit(axis),advance/angle);
                    let &mut (centre,a0,r0) = screw.get_or_insert((center,a,rise));
                    if (dot(a,a0).abs()-1.).abs() > 1e-12 || off_axis(center,centre,a0) > eps
                        || (rise-r0).abs() > 1e-12*(1.+r0.abs()) { return None }
                    let (p,q) = (b.a.point(b.ta[0]),b.a.point(b.ta[1]));
                    if found.iter().any(|g| {
                        let (x,y) = (g.curve.point(g.t[0]),g.curve.point(g.t[1]));
                        (distance(x,p) <= eps && distance(y,q) <= eps) || (distance(x,q) <= eps && distance(y,p) <= eps)
                    }) { continue }
                    // the sign turning `X_u × X_φ` outward, read where the face's own surface is
                    let carry = Carry::Screw {center:centre,axis:a0,angle:1.,advance:r0};
                    let (s,phi) = (0.5*(b.ta[0]+b.ta[1]),0.5*angle);
                    let (x0,dx) = b.a.d1(s);
                    let x = carry.at(x0,phi);
                    let raw = cross(carry.dir(scale(dx,b.ta[1]-b.ta[0]),phi),carry.rate(x));
                    let n = f.surface.normal([0.5,0.5])?;
                    let outward = if f.reversed { scale(n,-1.) } else { n };
                    let sign = dot(raw,outward).signum();
                    if sign == 0. { return None }
                    found.push(Generator {curve:b.a.clone(),t:b.ta,sign});
                }
                Surface::Plane(frame) => caps.push((frame.o,frame.z)),
                _ => unreachable!("every face read a screw's or a plane"),
            }
        }
        let (centre,axis,rise) = screw?;
        // the ends: planes square to the axis
        let mut ends = [f64::INFINITY,f64::NEG_INFINITY];
        for (o,z) in caps {
            if (dot(unit(z),axis).abs()-1.).abs() > 1e-9 { return None }
            let h = dot(sub(o,centre),axis);
            ends = [ends[0].min(h),ends[1].max(h)];
        }
        if !(ends[0] < ends[1]) { return None }
        // the section's loop: each generator run on from where the last ended
        let mut generators = vec![found.swap_remove(0)];
        while !found.is_empty() {
            let last = generators.last().expect("a generator");
            let end = last.curve.point(last.t[1]);
            let k = found.iter().position(|g| distance(g.curve.point(g.t[0]),end) <= eps || distance(g.curve.point(g.t[1]),end) <= eps)?;
            let mut g = found.swap_remove(k);
            if distance(g.curve.point(g.t[0]),end) > eps { g.t = [g.t[1],g.t[0]]; g.sign = -g.sign; }
            generators.push(g);
        }
        let (first,last) = (&generators[0],generators.last().expect("a generator"));
        if generators.len() < 2 || distance(first.curve.point(first.t[0]),last.curve.point(last.t[1])) > eps { return None }
        let reach = generators.iter().map(|g| match &g.curve {
            Curve::Line {..} => off_axis(g.curve.point(g.t[0]),centre,axis).max(off_axis(g.curve.point(g.t[1]),centre,axis)),
            c => { let (lo,hi) = c.bounds(g.t); super::closed::corners_of((lo,hi)).into_iter().map(|p| off_axis(p,centre,axis)).fold(0.,f64::max) }
        }).fold(0.,f64::max);
        Some(Thread {centre,axis,rise,generators,ends,reach})
    }

    /// **`x`, a point of the endless thread, as the thread's own**: moved along the axis by the
    /// whole leads that bring it nearest the middle of the thread's length — the screw's whole turns
    /// carry the endless thread onto itself point by point, every normal kept.
    fn own(&self,x: V) -> V {
        let lead = TAU*self.rise;
        let at = dot(sub(x,self.centre),self.axis);
        crate::util::space::add(x,scale(self.axis,lead*((0.5*(self.ends[0]+self.ends[1])-at)/lead).round()))
    }

    /// The screw carrying the thread onto itself, `φ` its turn in radians.
    fn screw(&self) -> Carry { Carry::Screw {center:self.centre,axis:self.axis,angle:1.,advance:self.rise} }

    /// Generator `g`'s point at the fraction `u` of its run, turned by `φ`: the point, its rate
    /// along `u`, and the thread's outward normal there.
    fn at(&self,g: usize,u: f64,phi: f64) -> (V,V,V) {
        let gen = &self.generators[g];
        let (p,dp) = gen.curve.d1(gen.t[0]+u*(gen.t[1]-gen.t[0]));
        let c = self.screw();
        let x = c.at(p,phi);
        let xu = c.dir(scale(dp,gen.t[1]-gen.t[0]),phi);
        (x,xu,scale(unit(cross(xu,c.rate(x))),gen.sign))
    }

    /// **Whether the thread's ends play no part within the reach** — the cylinder of radius `r`
    /// about the line through `o` along the unit `z`, over `span` along it, less the cylinder of
    /// radius `inner` about it (a face gear's ring) — under the observer's turn about that line: the
    /// cylinder about the thread's axis holding it, met with the reach, stands along the thread's
    /// axis in one stretch or two (`stretches`), each wholly within the thread's length or wholly
    /// past one of its ends, and one within. So wherever the slid thread is within the reach the
    /// endless one is the same, but past its ends, where the thread is not (`Rack::exists`): no
    /// end of it, and no edge where an end meets a face, comes within the reach. Read in closed
    /// form: in the plane square to the observer's axis, the thread's band about its axis met with
    /// the reach's ring, at the height where the thread's cylinder is widest within the reach's span.
    fn ends_clear(&self,o: V,z: V,inner: f64,r: f64,span: [f64;2]) -> bool {
        // (read only with the thread's axis square to the observer's)
        if dot(self.axis,z).abs() > 1e-12 { return false }
        let [lo,hi] = self.ends;
        let Some(stretches) = self.stretches(o,z,inner,r,span) else { return true };
        let within = |[a,b]: [f64;2]| a >= lo && b <= hi;
        let past = |[a,b]: [f64;2]| b < lo || a > hi;
        stretches.iter().all(|&x| within(x) || past(x)) && stretches.iter().any(|&x| within(x))
    }

    /// **The stretches along the thread's axis, from its centre, within which its band meets the
    /// reach** (`ends_clear`, the two axes square), held by them: none where the band misses the
    /// reach. In the plane
    /// square to the observer's axis the band, over the span, is the strip of offsets from the
    /// thread's axis across it as wide as the band is at the height nearest that axis; a point
    /// `σ` along the thread's axis from the observer's, its offset across within the strip, stands
    /// from the observer's axis between `√(σ² + m²)` and `√(σ² + M²)`, `m` and `M` the strip's
    /// least and greatest offsets: within the reach's radius where `|σ| ≤ √(r² − m²)`, and past its
    /// hole where `|σ| ≥ √(inner² − M²)`.
    fn stretches(&self,o: V,z: V,inner: f64,r: f64,span: [f64;2]) -> Option<Vec<[f64;2]>> {
        let (c,a) = (self.centre,self.axis);
        // the thread's axis's height along the observer's, and the height within the span nearest it
        let h = dot(sub(c,o),z);
        let near = h.clamp(span[0],span[1]);
        let wide = self.reach*self.reach-(near-h)*(near-h);
        if wide < 0. { return None }
        let wide = wide.sqrt();
        // in the plane: the axis's offset from the observer's across it, and the strip's least and
        // greatest offsets
        let e = dot(sub(c,o),unit(cross(z,a)));
        let m = if e-wide > 0. { e-wide } else if e+wide < 0. { e+wide } else { 0. };
        let big = (e-wide).abs().max((e+wide).abs());
        if m.abs() > r { return None }
        let s = (r*r-m*m).sqrt();
        let g = if inner > big { (inner*inner-big*big).sqrt() } else { 0. };
        if g >= s { return None }
        // (from the observer's axis along the thread's to the thread's centre)
        let at = dot(sub(c,o),a);
        Some(if g > 0. { vec![[-s-at,-g-at],[g-at,s-at]] } else { vec![[-s-at,s-at]] })
    }
}

/// **The motion a rack's** (`read`): the thread's turn read as its slide, seen from the observer's
/// turn (`path`, its pose `O(t)⁻¹ · slide(t δ)`), the twists it moves the tool by at the roll's two
/// ends (`n · V` affine between them), the roll between the period's copies (`step`, `L/δ`) and how
/// many distinct copies the observer's turn makes of one (`copies`).
pub(crate) struct Rack { path: Trajectory,observer: Screw,ends: [(f64,Twist);2],step: f64,copies: usize,
    /// How fast a point of the slid endless thread moves along the axis against the thread's ends:
    /// the screw's turn read as a slide, less its own advance, which carries the ends with it.
    along: f64 }

impl Rack {
    /// The rack `path` is to `thread` over `roll`: `path` a screw about the thread's line seen from
    /// a turn, the roll whole turns of that turn and whole leads of the slide the screw is to the
    /// thread, the slide moving the thread. None for any other motion.
    pub(crate) fn read(thread: &Thread,path: &Trajectory,roll: [f64;2]) -> Result<Option<Rack>,Unbuilt> {
        let Trajectory::Relative {source,observer} = path else { return Ok(None) };
        let (Trajectory::Twist(s),Trajectory::Twist(o)) = (&**source,&**observer) else { return Ok(None) };
        let eps = 1e-9*(1.+norm(thread.centre)+thread.reach);
        let along = dot(unit(s.axis),thread.axis);
        if (along.abs()-1.).abs() > 1e-12 || off_axis(s.origin,thread.centre,thread.axis) > eps { return Ok(None) }
        // the screw's turn read as the slide it is to the thread
        let delta = s.advance/TAU*along-thread.rise*s.ratio*along;
        if delta == 0. || o.ratio == 0. || o.advance != 0. { return Ok(None) }
        let length = (roll[1]-roll[0]).abs();
        let lead = TAU*thread.rise;
        let whole = |x: f64| x >= 0.5 && (x-x.round()).abs() <= 1e-9*x.max(1.);
        // (the roll whole turns of the observer and whole leads of the slide: the endless motion's sweep)
        if !whole(o.ratio.abs()*length/TAU) || !whole(length*delta.abs()/lead.abs()) { return Ok(None) }
        let step = lead/delta;
        let per = TAU/(o.ratio*step).abs();
        if !whole(per) { return Ok(None) }
        let slide = Screw {origin:thread.centre,axis:thread.axis,ratio:0.,advance:TAU*delta};
        let path = Trajectory::Relative {source:Box::new(Trajectory::Twist(slide)),observer:Box::new(Trajectory::Twist(*o))};
        let [a,b] = [roll[0].min(roll[1]),roll[0].max(roll[1])];
        let ends = [(a,Twist::body(path.at(a)?)),(b,Twist::body(path.at(b)?))];
        Ok(Some(Rack {path,observer:*o,ends,step,copies:per.round() as usize,along:-thread.rise*s.ratio*along}))
    }

    /// **The instant the point `x` with outward normal `n` touches**: the root of `n · V_t(x)`,
    /// affine in `t`; none where it does not change (the point slides along itself throughout).
    fn contact(&self,x: V,n: V) -> Option<f64> {
        let [(a,wa),(b,wb)] = &self.ends;
        let (fa,fb) = (dot(n,wa.velocity(x)),dot(n,wb.velocity(x)));
        let t = a+(b-a)*fa/(fa-fb);
        t.is_finite().then_some(t)
    }

    /// **Whether the endless thread's point `x` is the thread's at the instant `t`**: where the
    /// slide has carried it to stands between the thread's ends (`Thread::ends_clear`).
    fn exists(&self,thread: &Thread,x: V,t: f64) -> bool {
        let at = dot(sub(x,thread.centre),thread.axis)+self.along*t;
        at >= thread.ends[0] && at <= thread.ends[1]
    }

    /// **How `n · V_t(x)` changes over the roll**, its slope in `t`: zero where the point never
    /// touches (`contact` none, or as far along the roll as rounding lets it stand).
    fn slope(&self,x: V,n: V) -> f64 {
        let [(a,wa),(b,wb)] = &self.ends;
        (dot(n,wb.velocity(x))-dot(n,wa.velocity(x)))/(b-a)
    }

    /// `x` carried to the instant `t`.
    fn carried(&self,x: V,t: f64) -> Result<V,Unbuilt> { Ok(self.path.pose(t)?.point(x)) }

    /// The `m`th copy of the period's sheets: the observer's pose `m` steps on.
    fn copy(&self,m: usize) -> Result<Rigid,Unbuilt> {
        let q = Trajectory::Twist(self.observer).pose(m as f64*self.step)?;
        Ok(Rigid {r:q.r,t:q.p})
    }

}

/// An element of the thread's section: a face (generator `k` screwed) or the fan of corner `k`
/// (where generator `k` starts).
#[derive(Clone,Copy,Debug,PartialEq)]
enum Element { Face(usize),Fan(usize) }

/// What a corner of the section does at one turn `φ`: its point, the instants its two faces touch
/// there (the face before it, then the face it starts), where each carries it, and whether it is
/// convex — the face it starts leaving it behind the face before it.
#[derive(Clone,Copy,Debug)]
struct Corner { point: V,times: [f64;2],rails: [V;2],convex: bool }

/// The road's reading at one turn: each corner's.
fn corners(thread: &Thread,rack: &Rack,phi: f64) -> Result<Vec<Corner>,Unbuilt> {
    (0..thread.generators.len()).map(|k| corner(thread,rack,k,phi)).collect()
}

/// Corner `k`'s reading at the turn `φ`.
fn corner(thread: &Thread,rack: &Rack,k: usize,phi: f64) -> Result<Corner,Unbuilt> {
    let m = thread.generators.len();
    let before = thread.at((k+m-1)%m,1.,phi).2;
    let (point,into,after) = thread.at(k,0.,phi);
    let [Some(t0),Some(t1)] = [rack.contact(point,before),rack.contact(point,after)] else { return Err(Unbuilt::Curved {at:point}) };
    Ok(Corner {point,times:[t0,t1],rails:[rack.carried(point,t0)?,rack.carried(point,t1)?],convex:dot(before,into) < 0.})
}

/// **The sheets charted by the observer's slices** (as cadrs charts a cut by its mate, by slices of
/// the blank): the observer's turn about `z` and the thread's slide along its axis, square to `z`,
/// both keep a point's height along `z`, so a sheet's point at a height is its thread point's
/// there — and a thread point's height is `h_c + |ρ| sin ψ`, `ρ` its offset from the thread's axis
/// and `ψ = ψ₀ + s φ` its angle about it from the way toward the observer's axis (`toward`, `s`
/// the side the screw turns it), so the turn at which the point of a generator at `w` stands at
/// height `h` is read in closed form, on the side facing the observer's axis (`cos ψ > 0`) and in
/// the period of the window (`middle`). Over `(w, h)` a flank's sheet runs as its tooth's profile
/// does from slice to slice, where over `(w, φ)` it ran as the screw carried its points across
/// the profile, fastest at the window's ends: a flank of the worm wheel within a quarter of the
/// tolerance on 21 × 45 poles over the slices, 23 × 62 over the turn (and its file 12.7 MB, not
/// 19.8; cadrs's, within 1e-8 of the tool's size, on 28 × 10).
#[derive(Clone,Copy,Debug)]
struct Slices { o: V,z: V,toward: V,side: f64,height: f64,middle: f64,span: [f64;2] }

impl Slices {
    /// **The chart of `run` by slices square to the observer's axis** (through `o` along the unit
    /// `z`) over the heights `span`, its turns in the period about `middle` — taken where it reads
    /// every point of the run's sheets within the reach (of radius `r` about that axis), in closed
    /// form: the thread's axis square to `z` and farther from the observer's than `r`, so no point
    /// on its far side (`cos ψ ≤ 0`, at least that far off along `toward`, which neither motion
    /// changes) is ever within the reach; and every generator of the run, its whole run (a line's
    /// nearest the axis in closed form; any other generator is not read), farther from the thread's
    /// axis than any slice stands from it, so each slice has its turn. The window is narrower than a
    /// period and centred on `middle`, so a point the window's turns carry into the reach is read
    /// at its own turn. None otherwise, and the sheets are charted over the turn.
    fn new(thread: &Thread,run: &[Element],o: V,z: V,r: f64,middle: f64,span: [f64;2]) -> Option<Slices> {
        if dot(thread.axis,z).abs() > 1e-12 { return None }
        let across = cross(z,thread.axis);
        let way = dot(sub(o,thread.centre),across);
        if !(way.abs() > r) { return None }
        let toward = scale(across,way.signum());
        let height = dot(sub(thread.centre,o),z);
        let sl = Slices {o,z,toward,side:dot(cross(thread.axis,toward),z),height,middle,span};
        let farthest = (span[0]-height).abs().max((span[1]-height).abs());
        let generators = run.iter().flat_map(|&el| match el { Element::Face(k) => vec![k],Element::Fan(k) => vec![k,(k+thread.generators.len()-1)%thread.generators.len()] });
        for g in generators {
            let gen = &thread.generators[g];
            let Curve::Line {..} = gen.curve else { return None };
            let [p,q] = gen.t.map(|t| sl.radial(thread,gen.curve.point(t)));
            let d = sub(q,p);
            let w = if dot(d,d) > 0. { (-dot(p,d)/dot(d,d)).clamp(0.,1.) } else { 0. };
            if !(norm(crate::util::space::add(p,scale(d,w))) > farthest) { return None }
        }
        Some(sl)
    }
    /// The height of the slice the fraction `s` of the way over the span.
    fn height_at(&self,s: f64) -> f64 { self.span[0]+s*(self.span[1]-self.span[0]) }
    /// `p`'s offset from the thread's axis, square to it.
    fn radial(&self,thread: &Thread,p: V) -> V { let q = sub(p,thread.centre); sub(q,scale(thread.axis,dot(q,thread.axis))) }
    /// The turn at which the thread's point that stands at `p` unturned stands at height `h`, facing
    /// the observer's axis, in the window's period; None where it never reaches that height.
    fn turn(&self,thread: &Thread,p: V,h: f64) -> Option<f64> {
        let rho = self.radial(thread,p);
        let sine = (h-self.height)/norm(rho);
        if !(sine.abs() < 1.) { return None }
        let psi0 = dot(rho,self.z).datan2(dot(rho,self.toward));
        let phi = self.side*(sine.dasin()-psi0);
        Some(phi+TAU*((self.middle-phi)/TAU).round())
    }
    /// The turn at which generator `g`'s point at `u` along it stands at height `h`.
    fn generator_turn(&self,thread: &Thread,g: usize,u: f64,h: f64) -> Option<f64> {
        let gen = &thread.generators[g];
        self.turn(thread,gen.curve.point(gen.t[0]+u*(gen.t[1]-gen.t[0])),h)
    }
}

/// **A way the run's sheets are charted** (`fitted`): one row read at each site along (`row`: the
/// readings every point of it shares, read once), and each element's point of it at `w` across.
trait Chart: Sync {
    type Row: Send+Sync;
    fn row(&self,s: f64) -> Result<Self::Row,Unbuilt>;
    fn point(&self,row: &Self::Row,e: usize,w: f64) -> Result<V,Unbuilt>;
}

/// **Over the screw's turn** across the window: a row is the turn and its corners.
struct Turns<'a> { thread: &'a Thread,rack: &'a Rack,run: &'a [Element],window: [f64;2] }

impl Chart for Turns<'_> {
    type Row = (f64,Vec<Corner>);
    fn row(&self,s: f64) -> Result<(f64,Vec<Corner>),Unbuilt> {
        let phi = self.window[0]+s*(self.window[1]-self.window[0]);
        Ok((phi,corners(self.thread,self.rack,phi)?))
    }
    fn point(&self,(phi,at): &(f64,Vec<Corner>),e: usize,w: f64) -> Result<V,Unbuilt> {
        sheet_point(self.thread,self.rack,self.run[e],w,*phi,&|k| Ok(at[k]))
    }
}

/// **Over the observer's slices** (`Slices`): a row is its height, each corner read at the turn it
/// stands at there (so two elements sharing one read the same points), and each element's span
/// across charted there (`Joints`); a face's point inside it read at its own turn for the height.
struct Sliced<'a> { sl: Slices,thread: &'a Thread,rack: &'a Rack,run: &'a [Element],joints: Joints }

/// A slice's readings (`Sliced`): its height, each corner there (none where it never stands
/// there), and each element's span across.
struct Slice { h: f64,at: Vec<Option<Corner>>,ranges: Vec<[f64;2]> }

impl Sliced<'_> {
    /// Element `e`'s point at `w` across the whole of it, at height `h`, `at` the corners there.
    fn whole(&self,h: f64,at: &[Option<Corner>],e: usize,w: f64) -> Result<V,Unbuilt> {
        let missed = || unfitted("a slice no point of the thread reaches");
        let el = self.run[e];
        let phi = match el { Element::Face(k) if w > 0. && w < 1. => self.sl.generator_turn(self.thread,k,w,h).ok_or_else(missed)?,_ => 0. };
        sheet_point(self.thread,self.rack,el,w,phi,&|k| at[k].ok_or_else(missed))
    }
    /// The corners at height `h`.
    fn corners_at(&self,h: f64) -> Vec<Option<Corner>> {
        (0..self.thread.generators.len()).map(|k| self.sl.generator_turn(self.thread,k,0.,h)
            .and_then(|phi| corner(self.thread,self.rack,k,phi).ok())).collect()
    }
}

impl Chart for Sliced<'_> {
    type Row = Slice;
    fn row(&self,s: f64) -> Result<Slice,Unbuilt> {
        let h = self.sl.height_at(s);
        let at = self.corners_at(h);
        let ranges = (0..self.run.len()).map(|e| self.joints.range(self,h,&at,e)).collect::<Result<_,_>>()?;
        Ok(Slice {h,at,ranges})
    }
    fn point(&self,row: &Slice,e: usize,w: f64) -> Result<V,Unbuilt> {
        let [a,b] = row.ranges[e];
        self.whole(row.h,&row.at,e,a+w*(b-a))
    }
}

/// **Element `el`'s sheet at `w` across it**, a face's inside read at the turn `φ`, `at` each
/// corner's reading: its rails exactly the corners' (so two elements sharing one read the same
/// points there).
fn sheet_point(thread: &Thread,rack: &Rack,el: Element,w: f64,phi: f64,at: &dyn Fn(usize) -> Result<Corner,Unbuilt>) -> Result<V,Unbuilt> {
    let m = thread.generators.len();
    match el {
        Element::Face(k) if w == 0. => Ok(at(k)?.rails[1]),
        Element::Face(k) if w == 1. => Ok(at((k+1)%m)?.rails[0]),
        Element::Face(k) => {
            let (x,_,n) = thread.at(k,w,phi);
            let t = rack.contact(x,n).ok_or(Unbuilt::Curved {at:x})?;
            rack.carried(x,t)
        }
        Element::Fan(k) if w == 0. => Ok(at(k)?.rails[0]),
        Element::Fan(k) if w == 1. => Ok(at(k)?.rails[1]),
        Element::Fan(k) => { let c = at(k)?; let [t0,t1] = c.times; rack.carried(c.point,t0+w*(t1-t0)) }
    }
}

/// **Where element `el`'s sheet at `w` across it comes from** (`sheet_point`'s, at the turn `φ`,
/// `at` each corner's reading): the thread's point and the instant it touches.
fn sheet_source(thread: &Thread,rack: &Rack,el: Element,w: f64,phi: f64,at: &[Corner]) -> Option<(V,f64)> {
    let m = thread.generators.len();
    match el {
        Element::Face(k) if w == 0. => Some((at[k].point,at[k].times[1])),
        Element::Face(k) if w == 1. => { let c = &at[(k+1)%m]; Some((c.point,c.times[0])) }
        Element::Face(k) => { let (x,_,n) = thread.at(k,w,phi); Some((x,rack.contact(x,n)?)) }
        Element::Fan(k) => { let c = &at[k]; Some((c.point,c.times[0]+w*(c.times[1]-c.times[0]))) }
    }
}

/// **Element `el`'s points within the reach at turn `φ`**, `count` + 1 of them across it read
/// exactly (none of a concave corner's fan, which has none), each the thread's where it touches
/// (`Rack::exists`): a point of the endless thread past its ends sweeps nothing.
fn reached<'a>(thread: &'a Thread,rack: &'a Rack,el: Element,phi: f64,at: &'a [Corner],count: usize,inside: &'a dyn Fn(V) -> bool)
    -> impl Iterator<Item=V> + 'a {
    let fan_of_concave = matches!(el,Element::Fan(k) if !at[k].convex);
    (0..=count).filter(move |_| !fan_of_concave).filter_map(move |i| {
        let w = i as f64/count as f64;
        let (x,t) = sheet_source(thread,rack,el,w,phi,at)?;
        if !rack.exists(thread,x,t) { return None }
        sheet_point(thread,rack,el,w,phi,&|k| Ok(at[k])).ok()
    }).filter(move |&p| inside(p))
}

/// The degree the sheets are fitted at, both ways.
const DEGREE: usize = 5;

/// How many turns of one period the window is looked for at, and how many points across each
/// element at each.
const LOOKS: usize = 720;
const ACROSS: usize = 12;

/// How many turns of a run's window, and points across each of its faces, the road's two premises
/// are read at (`touching`).
const PREMISES: [usize;2] = [96,24];

/// **The road's two premises over a run's window** (`candidates`): every point of each face of the
/// run touches at an instant of the roll, `n · V` changing over it the same way across the face —
/// where its slope crosses zero the point touches at no instant, and the face's sheet runs off to
/// either end of the endless roll, which no chart over the turn holds; and each fan of the run
/// bounds the sweep between the instants its two faces touch — their slopes of one sign, so `n₁ · V`
/// and `n₂ · V` differ in sign between those instants: where they are of opposite signs they differ
/// outside them, on two rays of the roll. Read at `PREMISES` turns of the window and points across
/// each face; a run that breaks either is refused by name, at a witness on the thread (`own`).
fn touching(thread: &Thread,rack: &Rack,run: &[Element],window: [f64;2]) -> Result<(),Unbuilt> {
    let m = thread.generators.len();
    for &el in run {
        let mut sign = 0.;
        for j in 0..=PREMISES[0] {
            let phi = window[0]+(window[1]-window[0])*j as f64/PREMISES[0] as f64;
            match el {
                Element::Face(k) => for i in 0..=PREMISES[1] {
                    let (x,_,n) = thread.at(k,i as f64/PREMISES[1] as f64,phi);
                    let s = rack.slope(x,n).signum();
                    if sign == 0. { sign = s }
                    if s == 0. || s != sign {
                        return Err(Unbuilt::Failed(KernelError::failed(format!("the thread's face {k} touches at no instant at {:?} (its turn {phi:.6} within \
                            its window): its sheet runs off along the endless roll, which the turn's chart does not hold",thread.own(x)))))
                    }
                },
                Element::Fan(k) => {
                    let before = thread.at((k+m-1)%m,1.,phi).2;
                    let (x,_,after) = thread.at(k,0.,phi);
                    if !(rack.slope(x,before)*rack.slope(x,after) > 0.) {
                        return Err(Unbuilt::Failed(KernelError::failed(format!("the thread's corner {k} at {:?} (its turn {phi:.6} within its window) bounds \
                            the sweep on two rays of the roll, not between the instants its faces touch",thread.own(x)))))
                    }
                }
            }
        }
    }
    Ok(())
}

/// **The window of turns `looked` marks**, one period's `LOOKS` of them: the shortest arc of the
/// period holding them all — the period less its longest run of turns not marked — and a little
/// past it either way; refused where it spans the period.
fn window_of(looked: &[bool]) -> Result<[f64;2],Unbuilt> {
    let gaps = (0..LOOKS).filter(|&j| !looked[j] && looked[(j+LOOKS-1)%LOOKS])
        .map(|j| (j,(0..LOOKS).take_while(|&i| !looked[(j+i)%LOOKS]).count()));
    // (the longest gap, the first of equals)
    let (gap,gap_len) = gaps.fold((0,0),|best,(j,l)| if l > best.1 { (j,l) } else { best });
    if gap_len == 0 { return Err(Unbuilt::Failed(KernelError::failed("the thread's window spans its period"))) }
    let (start,len) = ((gap+gap_len)%LOOKS,LOOKS-gap_len);
    let dphi = TAU/LOOKS as f64;
    let spare = 2.+0.05*len as f64;
    let window = [-PI+dphi*(start as f64-spare),-PI+dphi*((start+len) as f64-1.+spare)];
    if window[1]-window[0] >= TAU-2.*dphi { return Err(Unbuilt::Failed(KernelError::failed("the thread's window spans its period"))) }
    Ok(window)
}

/// **The candidates of the swept solid within `reach`** (see the module), or None where the tool
/// is no thread, the motion no rack to it, its ends play a part within the reach, or the reach is no
/// cylinder (or ring) about the observer's axis: per copy of the period, one candidate for each run
/// of the section's elements that reach the reach, over its own window of turns (`window_of`),
/// their sheets fitted within `tol / 4` on one grid along them (the observer's slices where they
/// read them, else the turn, `fitted`) — or,
/// where one copy's sector holds it apart, that one copy and its sector. No meeting is given: the
/// elements of one candidate share their rails, and two copies meet nowhere the trim does not find.
pub fn candidates(tool: &Brep,path: &Trajectory,roll: [f64;2],reach: &Reach,tol: f64) -> Result<Option<Generated>,Unbuilt> {
    let Reach::Turned {o,z,inner,r,span} = *reach else { return Ok(None) };
    let Some(thread) = Thread::read(tool) else { return Ok(None) };
    let Some(rack) = Rack::read(&thread,path,roll)? else { return Ok(None) };
    if !thread.ends_clear(o,z,inner,r,span) {
        if crate::debug() { eprintln!("generated: the thread's ends reach the blank: not the rack's road") }
        return Ok(None)
    }
    let m = thread.generators.len();
    let elements: Vec<Element> = (0..m).flat_map(|k| [Element::Fan(k),Element::Face(k)]).collect();
    let inside = |p: V| { let (h,rho) = (dot(sub(p,o),z),off_axis(p,o,z)); rho <= r && rho >= inner && h >= span[0] && h <= span[1] };
    // **the windows**: the turns of one period at which each element's sheet reaches the reach
    let seen: Vec<Vec<bool>> = {
        let mut seen = vec![vec![false;LOOKS];elements.len()];
        for j in 0..LOOKS {
            let phi = -PI+TAU*j as f64/LOOKS as f64;
            // (a turn at which a corner touches at no instant — its faces' normals square to the
            // motion's rate there, the point sliding along itself throughout — is no turn that reaches)
            let Ok(at) = corners(&thread,&rack,phi) else { continue };
            for (e,&el) in elements.iter().enumerate() {
                if reached(&thread,&rack,el,phi,&at,ACROSS,&inside).next().is_some() { seen[e][j] = true }
            }
        }
        seen
    };
    let looked: Vec<bool> = (0..LOOKS).map(|j| seen.iter().any(|s| s[j])).collect();
    if looked.iter().all(|&x| x) || !looked.iter().any(|&x| x) {
        if crate::debug() { eprintln!("generated: the thread reaches the blank at {} of {LOOKS} turns: no window",looked.iter().filter(|&&x| x).count()) }
        return Ok(None)
    }
    // **the runs of elements reaching it**, round the section: a fan between two faces reaching it
    // reaches it too; a concave corner's (its two faces' sheets crossing, not meeting along a rail)
    // and a whole section's (a tube, no tooth of a rack) are refused by name
    let n = elements.len();
    let mut reaching: Vec<bool> = seen.iter().map(|s| s.iter().any(|&x| x)).collect();
    for e in 0..n {
        if matches!(elements[e],Element::Fan(_)) && reaching[(e+n-1)%n] && reaching[(e+1)%n] { reaching[e] = true }
    }
    if reaching.iter().all(|&x| x) { return Err(Unbuilt::Failed(KernelError::failed("the thread's whole section reaches the blank"))) }
    let first = (0..n).find(|&e| reaching[e] && !reaching[(e+n-1)%n]).expect("a run begins");
    let mut found: Vec<Vec<usize>> = Vec::new();
    for i in 0..n {
        let e = (first+i)%n;
        if !reaching[e] { continue }
        if i > 0 && reaching[(e+n-1)%n] { found.last_mut().expect("a run").push(e) } else { found.push(vec![e]) }
    }
    // each run's window: the turns at which any of its elements reaches, held by the shortest arc of
    // the period (the period less its longest run of turns at which none does) and a little past
    // it — the worm wheel's tooth space one run over one window; a face gear's two, a flank and the
    // crest corner after it at some turns and the other crest corner at others, its crest's sheet
    // standing where the worm's end is
    let mut runs: Vec<(Vec<Element>,[f64;2])> = Vec::new();
    for run in &found {
        let looked: Vec<bool> = (0..LOOKS).map(|j| run.iter().any(|&e| seen[e][j])).collect();
        let window = window_of(&looked)?;
        let middle = corners(&thread,&rack,0.5*(window[0]+window[1]))?;
        for &e in run {
            if let Element::Fan(k) = elements[e] { if !middle[k].convex { return Err(Unbuilt::Curved {at:middle[k].point}) } }
        }
        runs.push((run.iter().map(|&e| elements[e]).collect(),window));
    }
    if crate::debug() { eprintln!("generated: runs {runs:?} over windows of the turn, {} copies",rack.copies) }
    for (run,window) in &runs { touching(&thread,&rack,run,*window)? }
    // **the chart**: by the observer's slices over the reach's span and a little past it (so no
    // sheet ends in the plane the reach ends in), where they read the run's sheets (`Slices::new`);
    // else the turn's
    let slab = SLAB*(span[1]-span[0]);
    let chains: Vec<Brep> = runs.iter().map(|(run,window)| {
        let (run,window) = (&run[..],*window);
        let middle = 0.5*(window[0]+window[1]);
        let nets = match Slices::new(&thread,run,o,z,r,middle,[span[0]-slab,span[1]+slab]) {
            Some(sl) => {
                let joints = Joints::new(&sl,&thread,&rack,run,r*(1.+OUT))?;
                if crate::debug() { eprintln!("generated: {run:?} charted by the observer's slices, its ending faces cut on the cylinder of radius {:?}",joints.radius) }
                fitted(run,&Sliced {sl,thread:&thread,rack:&rack,run,joints},0.25*tol)?
            }
            None => {
                if crate::debug() { eprintln!("generated: {run:?} charted by the screw's turn") }
                fitted(run,&Turns {thread:&thread,rack:&rack,run,window},0.25*tol)?
            }
        };
        let named = nets.into_iter().zip(run).map(|(net,el)| (net,match el {
            Element::Face(k) => format!("generated face {k}"),Element::Fan(k) => format!("generated fan {k}") })).collect();
        crate::build::sheets(named).map_err(|e| Unbuilt::Failed(e.saying(|e| format!("the thread's generated sheets: {e}"))))
    }).collect::<Result<_,_>>()?;
    // **one copy's sector, where the copies stand apart**: the turns about the observer's axis the
    // period's sheets take within the reach, read at their exact points; where they span less than
    // a pitch by a margin either way, the sector a pitch wide about their middle holds the one copy
    // and its sides stand in the material between it and its neighbours
    if let Some(sector) = sector_of(&thread,&rack,&runs,reach,&inside)? {
        if crate::debug() { eprintln!("generated: one copy within {sector:?}") }
        return Ok(Some(Generated {candidates:chains,sector:Some((sector,rack.copies))}))
    }
    let mut out = Vec::new();
    for c in 0..rack.copies {
        let r = rack.copy(c)?;
        out.extend(chains.iter().map(|b| b.moved(&r)));
    }
    Ok(Some(Generated {candidates:out,sector:None}))
}

/// **Where a face ending the run is cut off, slice by slice** (as cadrs's links run between their
/// joints): every element of the run is charted whole across but a face ending it, which reaches
/// out past the rail it ends the run at — a flank's generator down to the worm's root, which never
/// nears the blank, its points touching far along the roll and carried far round the observer's
/// axis (99 mm from it at the bottom slice, where the middle slice's whole flank stays within 33):
/// such a face is charted from its rail out to where its slice first crosses the cylinder about
/// the observer's axis halfway between the reach's radius and the least any slice's far end stands
/// from the axis (`radius`) — a smooth curve on the sheet, so its net's last row — each crossing
/// found once a height. Where some slice's far end stands within the reach, there is no cylinder,
/// and the face is charted whole.
struct Joints { radius: Option<f64>,
    /// Each element's rail with its neighbour where it is a face ending the run: at `w = 1` (true,
    /// the run's first) or `w = 0` (its last).
    ending: Vec<Option<bool>>,found: std::sync::Mutex<BTreeMap<(usize,u64),f64>> }

impl Joints {
    /// The joints of `run`'s ending faces, past the reach's radius `r`, read on `RANGED` slices.
    fn new(sl: &Slices,thread: &Thread,rack: &Rack,run: &[Element],r: f64) -> Result<Joints,Unbuilt> {
        let n = run.len();
        let ending: Vec<Option<bool>> = (0..n).map(|e| match run[e] {
            Element::Face(_) if n > 1 && e == 0 => Some(true),
            Element::Face(_) if n > 1 && e == n-1 => Some(false),
            _ => None,
        }).collect();
        let chart = Sliced {sl:*sl,thread,rack,run,joints:Joints {radius:None,ending:ending.clone(),found:Default::default()}};
        let mut least = f64::INFINITY;
        for (e,&end) in ending.iter().enumerate() {
            let Some(rail_at_one) = end else { continue };
            let far = crate::util::par::indices(RANGED+1,|j| -> Result<f64,Unbuilt> {
                let h = sl.height_at(j as f64/RANGED as f64);
                Ok(off_axis(chart.whole(h,&chart.corners_at(h),e,if rail_at_one { 0. } else { 1. })?,sl.o,sl.z))
            }).into_iter().collect::<Result<Vec<f64>,_>>()?.into_iter().fold(f64::INFINITY,f64::min);
            least = least.min(far);
        }
        let radius = (least.is_finite() && least > r).then(|| 0.5*(r+least));
        Ok(Joints {radius,ending,found:Default::default()})
    }
    /// The span across element `e` of `chart`'s run charted at height `h` (`at` the corners
    /// there): from its rail to its joint where it is a face ending the run, else all of it.
    fn range(&self,chart: &Sliced,h: f64,at: &[Option<Corner>],e: usize) -> Result<[f64;2],Unbuilt> {
        let (Some(radius),Some(rail_at_one)) = (self.radius,self.ending[e]) else { return Ok([0.,1.]) };
        // (`x` the fraction of the way from the rail out to the far end)
        let w = |x: f64| if rail_at_one { 1.-x } else { x };
        let span = |w: f64| if rail_at_one { [w,1.] } else { [0.,w] };
        let key = (e,h.to_bits());
        if let Some(&x) = self.found.lock().expect("the joints").get(&key) { return Ok(span(w(x))) }
        let past = |x: f64| -> Result<bool,Unbuilt> { Ok(off_axis(chart.whole(h,at,e,w(x))?,chart.sl.o,chart.sl.z) > radius) };
        // the first step past the cylinder from the rail out, then halved to rounding
        let mut hi = None;
        for i in 1..=RANGED { let x = i as f64/RANGED as f64; if past(x)? { hi = Some(x); break } }
        let Some(hi) = hi else { return Err(unfitted("a slice of a face ending the run never leaves the reach")) };
        let mut failed = None;
        let (lo,hi) = crate::util::roots::bisect(hi-1./RANGED as f64,hi,|a,b| 0.5*(a+b),|a,b| { let m = 0.5*(a+b); m != a && m != b },
            |m| match past(m) { Ok(p) => !p,Err(why) => { failed.get_or_insert(why); false } });
        if let Some(why) = failed { return Err(why) }
        let x = 0.5*(lo+hi);
        self.found.lock().expect("the joints").insert(key,x);
        Ok(span(w(x)))
    }
}

/// How far past the reach's span the slices run, as a part of it: no round number, so the sheets'
/// ends stand clear of the reach's.
const SLAB: f64 = 0.00317;

/// How far past the reach's radius the faces ending a run must all reach for their joints to be
/// cut on a cylinder (`Joints`), as a part of it; on how many slices that is read, and in how many
/// steps across a face its joint is first sought.
const OUT: f64 = 0.0103;
const RANGED: usize = 64;

/// **What the rack's road found** (`candidates`): the candidates, no meeting between them known —
/// every copy's, or, where one copy's sector holds it apart from the others (`sector`), the one
/// copy's, with that sector (`Reach::Sector`) and how many copies the whole is.
pub struct Generated { pub candidates: Vec<Brep>,pub sector: Option<(Reach,usize)> }

/// The share of a pitch a copy's turns must stand clear of each side of its sector by.
const CLEAR: f64 = 0.04;

/// How finely the copy's sheets are read for the turns they take: along the turn, and across each
/// element.
const SPREAD: [usize;2] = [384,48];

/// **The sector of `reach` holding one copy** (`Reach::Sector`), or none where the copies' turns
/// within the reach overlap or come within `CLEAR` of a pitch of one another: the sheets' points
/// within the reach, read exactly on a grid of the window, their turns about the observer's axis
/// from the first.
fn sector_of(thread: &Thread,rack: &Rack,runs: &[(Vec<Element>,[f64;2])],reach: &Reach,inside: &dyn Fn(V) -> bool)
    -> Result<Option<Reach>,Unbuilt> {
    let Reach::Turned {o,z,inner,r,span} = *reach else { return Ok(None) };
    if rack.copies < 2 { return Ok(None) }
    let pitch = TAU/rack.copies as f64;
    // (the observer's axis must be the reach's: the copies turn about it)
    if (dot(unit(rack.observer.axis),z).abs()-1.).abs() > 1e-12 || off_axis(rack.observer.origin,o,z) > 1e-9*(1.+thread.reach) { return Ok(None) }
    let x = { let q = sub(thread.centre,o); let q = sub(q,scale(z,dot(q,z))); if norm(q) > 0. { unit(q) } else { return Ok(None) } };
    let y = cross(z,x);
    let mut turns: Vec<f64> = Vec::new();
    for (run,window) in runs {
        for j in 0..=SPREAD[0] {
            let phi = window[0]+(window[1]-window[0])*j as f64/SPREAD[0] as f64;
            let Ok(at) = corners(thread,rack,phi) else { continue };
            for &el in run {
                turns.extend(reached(thread,rack,el,phi,&at,SPREAD[1],inside).map(|p| { let q = sub(p,o); dot(q,y).atan2(dot(q,x)) }));
            }
        }
    }
    let Some(&first) = turns.first() else { return Ok(None) };
    let (lo,hi) = turns.iter().map(|&a| (a-first+PI).rem_euclid(TAU)-PI).fold((f64::INFINITY,f64::NEG_INFINITY),|(l,h),a| (l.min(a),h.max(a)));
    if hi-lo > pitch*(1.-2.*CLEAR) {
        if crate::debug() { eprintln!("generated: a copy within the reach spans {:.6} of a pitch {pitch:.6}: no sector",hi-lo) }
        return Ok(None)
    }
    Ok(Some(Reach::Sector {o,z,x,inner,r,span,from:first+0.5*(lo+hi)-0.5*pitch,pitch}))
}

/// The road's refusal of a sheet it could not fit or lay.
fn unfitted(why: &str) -> Unbuilt { Unbuilt::Failed(KernelError::failed(format!("the thread's generated sheets: {why}"))) }

/// **The run's sheets fitted on one grid along them** (`chart`'s: the slices', or the turn's), each
/// within `tol`: each element's rows across it interpolated at every site of the grid, through its
/// exact points (its rails the corners' points, shared with its neighbours), then their poles along
/// it (`nurbs::net_of_rows`). Each element's sites across it, and the run's sites along it, start
/// as few as the degree takes and are halved only where a point between two of them misses
/// (`refined`): a sheet bends harder in some places than others — a flank over the turn hardest at
/// the window's ends, where its miss at the middle of a span stood five orders of magnitude over
/// the miss at the window's middle, so a grid doubled all over to fit its ends (64 × 256, 108 MB
/// of STEP) carried eight times the poles one halved where it misses does (27 × 72). Each two
/// neighbours' shared rail is then one curve, laid as both nets' edge row.
fn fitted<C: Chart>(run: &[Element],chart: &C,tol: f64) -> Result<Vec<Net>,Unbuilt> {
    let even = |n: usize| -> Vec<f64> { (0..=n).map(|i| i as f64/n as f64).collect() };
    let mut across: Vec<Vec<f64>> = vec![even(DEGREE);run.len()];
    let mut along = even(DEGREE);
    loop {
        // every site along and halfway between each two (the misses along read there), each row
        // read once
        let halves: Vec<f64> = along.windows(2).flat_map(|w| [w[0],0.5*(w[0]+w[1])]).chain(along.last().copied()).collect();
        let rows: Vec<C::Row> = crate::util::par::map(&halves,|&s| chart.row(s)).into_iter().collect::<Result<_,_>>()?;
        let mut nets = Vec::with_capacity(run.len());
        let mut grown = false;
        let mut missed_along = vec![false;along.len()-1];
        for (e,&el) in run.iter().enumerate() {
            let tu = &across[e];
            let lines: Vec<BSpline> = crate::util::par::indices(along.len(),|i| {
                let pts = tu.iter().map(|&w| chart.point(&rows[2*i],e,w)).collect::<Result<Vec<V>,_>>()?;
                interpolate(&pts,tu,DEGREE).ok_or_else(|| unfitted("a row not interpolated"))
            }).into_iter().collect::<Result<_,_>>()?;
            let net = crate::nurbs::net_of_rows(&lines,&along,DEGREE).ok_or_else(|| unfitted("a column not interpolated"))?;
            let off = |u: f64,j: usize| -> Result<f64,Unbuilt> { Ok(distance(net.point(u,halves[j]),chart.point(&rows[j],e,u)?)) };
            // across: at the middle of each span of its sites, at every site along; along: at every
            // site across, halfway between each two sites along
            let read: Vec<(Vec<f64>,Vec<f64>)> = crate::util::par::indices(halves.len(),|j| -> Result<_,Unbuilt> {
                if j%2 == 0 { Ok((tu.windows(2).map(|w| off(0.5*(w[0]+w[1]),j)).collect::<Result<_,_>>()?,Vec::new())) }
                else { Ok((Vec::new(),tu.iter().map(|&u| off(u,j)).collect::<Result<_,_>>()?)) }
            }).into_iter().collect::<Result<_,_>>()?;
            let mut missed_across = vec![false;tu.len()-1];
            let (mut most_across,mut most_along) = (0f64,0f64);
            for (j,(a,b)) in read.iter().enumerate() {
                for (i,&miss) in a.iter().enumerate() { most_across = most_across.max(miss); missed_across[i] |= miss > tol; }
                for &miss in b { most_along = most_along.max(miss); missed_along[j/2] |= miss > tol; }
            }
            if crate::debug() { eprintln!("generated: {el:?} on {} × {}: misses {most_across:.2e} across, {most_along:.2e} along",tu.len()-1,along.len()-1) }
            if missed_across.iter().any(|&m| m) {
                across[e] = refined(tu,&missed_across);
                if across[e].len() > 513 { return Err(unfitted("a sheet not fitted across within the tolerance")) }
                grown = true;
            }
            nets.push(net);
        }
        if missed_along.iter().any(|&m| m) {
            along = refined(&along,&missed_along);
            if along.len() > 1025 { return Err(unfitted("a sheet not fitted along within the tolerance")) }
            grown = true;
        }
        if grown { continue }
        // each shared rail one curve, the edge row of both its nets
        for r in 1..run.len() {
            let rail = nets[r-1].poles.last().expect("a row of poles").clone();
            nets[r].poles[0] = rail;
        }
        return Ok(nets)
    }
}

/// **Interpolation sites halved where they miss** (`fitted`): each span of `sites` that `missed`
/// halved, then any span more than twice as long as a neighbour halved too, until none is — an
/// interpolant through sites crowded beside sparse ones sways between the sparse ones.
fn refined(sites: &[f64],missed: &[bool]) -> Vec<f64> {
    let mut out: Vec<f64> = vec![sites[0]];
    for (w,&m) in sites.windows(2).zip(missed) {
        if m { out.push(0.5*(w[0]+w[1])) }
        out.push(w[1]);
    }
    loop {
        let span = |k: usize,o: &[f64]| o[k+1]-o[k];
        let n = out.len()-1;
        let wide: Vec<usize> = (0..n).filter(|&k| (k > 0 && span(k,&out) > 2.*span(k-1,&out)*(1.+1e-12))
            || (k+1 < n && span(k,&out) > 2.*span(k+1,&out)*(1.+1e-12))).collect();
        if wide.is_empty() { return out }
        for &k in wide.iter().rev() { let m = 0.5*(out[k]+out[k+1]); out.insert(k+1,m) }
    }
}
