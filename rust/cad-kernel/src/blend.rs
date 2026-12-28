//! **A swept section's patch** (`Blend`): the face between an edge of a section and that edge's
//! image in the section a carry takes it to — a line's or a screw's — and what is read of it in
//! closed form: a line screwed (`ScrewedLine`) and a plane's cut of its sheet (`SheetCut`).
#[allow(unused_imports)]
use crate::util::fmath::Det;
use crate::util::space::{add,cross,dot,norm,scale,sub,unit};
use std::sync::Arc;
use crate::affine::Affine;
use crate::enclose::{Enclosed,Patch};
use crate::geom::*;
use crate::geom::{hull,newton,screwed_over};
use crate::nearest::{cut,nearest,Named,Part,Shape,Tiles};

/// A swept section's face between one of its edges and that edge's image in the section it is
/// carried to (`build::ruled`): `S(u, v) = carry_v((1 − v) A(a₀ + u Δa) + v B(b₀ + u Δb))`, each
/// edge at the same fraction `u` of its own parameter, `B` the image carried back to the start. A
/// whole-circle pair runs round once, periodic in `u`.
#[derive(Clone,Debug,PartialEq)]
pub struct Blend {
    pub a: Curve,pub ta: [f64;2],pub b: Curve,pub tb: [f64;2],pub carry: Carry,pub closed: bool,
    /// What is read once of it (`BlendKept`), empty until asked: no part of what it is.
    pub(crate) kept: BlendKept,
}

/// **What is read once of a swept section's patch and kept in it** (`util::kept`, #1082): its reach
/// (`Blend::reach`, the size a foot is judged by), a fitted section's points, eight a span over
/// `ta` (`carried_samples`), the cold search's grid (`Blend::grid`), and its parts enclosed
/// (`nearest::Tiles`).
#[derive(Clone,Debug,Default,PartialEq)]
pub(crate) struct BlendKept {
    pub(crate) reach: crate::util::kept::Kept<f64>,samples: crate::util::kept::Kept<Vec<(f64,V)>>,
    grid: crate::util::kept::Kept<(Vec<(V,V)>,Vec<V>)>,
    /// Its sections boxed (`Blend::cells`), and its parts a search of its nearest point begins from
    /// (`Blend::inverse`).
    cells: crate::util::kept::Kept<Sections>,stretches: crate::util::kept::Kept<Stretch>,
    tiles: crate::util::kept::Kept<Tiles<2>>,
    /// The number a thread's last feet on it are kept by (`util::warm`).
    own: crate::util::warm::Own,
}

/// A swept section's own box parts (`Blend::cells`), and over them the boxes of each two of the row
/// before, up to the one of them all.
struct Sections { arcs: Vec<Arcs>,cells: Vec<crate::enclose::Cell>,over: Vec<Vec<crate::enclose::I3>>,room: crate::util::kept::Room }

impl Sections {
    /// The box of them all.
    fn all(&self) -> crate::enclose::I3 { self.over.last().map_or(self.cells[0].2,|row| row[0]) }
    /// The box of the `i`th of the row `row`, 0 the cells'.
    fn of(&self,row: usize,i: usize) -> &crate::enclose::I3 { if row == 0 { &self.cells[i].2 } else { &self.over[row-1][i] } }
    /// The two that one is over, or the one.
    fn under(&self,row: usize,i: usize) -> std::ops::Range<usize> {
        2*i..(2*i+2).min(if row == 1 { self.cells.len() } else { self.over[row-2].len() })
    }
}

/// The two edges of a swept section over a stretch of its `u`, uncarried: enclosed, and their second
/// rates; and the halves of the stretch. One for every place its carry takes them.
struct Arcs {
    u: [f64;2],at: crate::util::kept::Kept<[Patch<1>;2]>,second: crate::util::kept::Kept<Option<[crate::enclose::I3;2]>>,
    halves: crate::util::kept::Kept<Box<[Arcs;2]>>,
}

impl Arcs {
    fn new(u: [f64;2]) -> Arcs { Arcs {u,at:Default::default(),second:Default::default(),halves:Default::default()} }
}

/// A stretch of a patch's `v`, one of the halves of the halves of the whole, and what a search keeps by
/// it (`Blend::near`): its turn's sine and cosine at its middle, its halves, and its part over each of the
/// section's cells.
#[derive(Default)]
struct Stretch {
    turn: crate::util::kept::Kept<(f64,f64)>,
    halves: crate::util::kept::Kept<Box<[Stretch;2]>>,
    parts: crate::util::kept::Kept<Vec<crate::util::kept::Kept<Box<Part<2>>>>>,
}


/// The most places for parts kept by stretch and cell, two megabytes of them.
const SLOTS: usize = 1 << 17;

/// What two halves of an `Arcs` take of that, or of a `Stretch`.
const HALVES: usize = 32;

/// The divisions of each way of the grid a cold search starts from (`Blend::searched`).
const GRID: usize = 16;

/// A level circle screwed (`Blend::level_circle`): the screw's centre, unit axis, turn and rise over
/// the patch's `v`, and the circle — its frame, square to the axis, and its radius.
#[derive(Clone,Copy,Debug)]
pub(crate) struct LevelCircle { pub centre: V,pub axis: V,pub angle: f64,pub rise: f64,pub frame: Frame,pub r: f64 }

impl LevelCircle {
    /// The `v` of the circle level with `p`: the circle rises alike all round.
    pub(crate) fn v_at(&self,p: V) -> f64 { dot(sub(p,self.frame.o),self.axis)/self.rise }
    /// `p` screwed back from `v` to the circle's own level.
    pub(crate) fn back(&self,p: V,v: f64) -> V {
        Carry::Screw {center:self.centre,axis:self.axis,angle:-self.angle*v,advance:-self.rise*v}.at(p,1.)
    }
}

/// `(x(v) − p) · x'(v)`, `x` the point `o` carried to `v` (`Pipe::feet_over`), written once over
/// `Num` in its own closed form: carried along a line by `δ`, `(o − p)·δ + |δ|² v`; by a screw
/// (centre `c`, unit axis `k`, turn `θ`, advance `a`), with `d = (o − c)∥ − (p − c)`, `u₁ = (o − c)⊥`
/// and `u₂ = k × u₁`, `a (d·k) + a² v + θ (d·u₂) cos θv − θ (d·u₁) sin θv` — the helix's own terms
/// cancelling (`u₁`, `u₂` square to `k` and to one another, the radius kept), so one sine is read
/// where the carried point's three coordinates' jets were.
struct Foot { linear: [f64;2],wave: [f64;2],turn: f64 }

impl Foot {
    fn new(carry: Carry,o: V,p: V) -> Foot {
        match carry {
            Carry::Line {delta} => Foot {linear:[dot(sub(o,p),delta),dot(delta,delta)],wave:[0.;2],turn:0.},
            Carry::Screw {center,axis:k,angle,advance} => {
                let w = sub(o,center);
                let along = scale(k,dot(w,k));
                let (u1,d) = (sub(w,along),sub(along,sub(p,center)));
                let u2 = cross(k,u1);
                Foot {linear:[advance*dot(d,k),advance*advance],wave:[angle*dot(d,u2),-angle*dot(d,u1)],turn:angle}
            }
        }
    }
}

impl crate::util::isolate::Formula for Foot {
    fn jet<T: crate::util::interval::Num>(&self,v: crate::util::interval::Jet<T>) -> crate::util::interval::Jet<T> {
        use crate::util::interval::Jet;
        let line = Jet::of(self.linear[0])+v.times(self.linear[1]);
        if self.turn == 0. { return line }
        let (s,c) = v.times(self.turn).sin_cos();
        line+c.times(self.wave[0])+s.times(self.wave[1])
    }
}

/// A ball's pipe (`Blend::pipe`): the screw that carries it, the circle square to its centre's
/// helix where the patch starts — its frame, `z` along the helix — and its radius.
#[derive(Clone,Copy,Debug)]
pub struct Pipe { pub carry: Carry,pub frame: Frame,pub r: f64 }

impl Pipe {
    /// `p` screwed back from `v` to the start's circle.
    pub fn back(&self,p: V,v: f64) -> V { self.carry.at(p,-v) }
    /// How far a point stands from the start's circle, `d` its offset from the circle's centre: its
    /// height off the circle's plane and its reach in it against the radius.
    fn off_back(&self,d: V) -> f64 {
        let h = dot(d,self.frame.z);
        let rho = (dot(d,d)-h*h).max(0.).sqrt();
        (rho-self.r).dhypot(h)
    }
    /// **Every foot of `p` on the spine over `[0, 1]`**, and its two ends: the roots of `g(v) =
    /// (H(v) − p)·H'(v)`, nought where `p − H(v)` stands square to the helix, isolated by its
    /// enclosures (`util::isolate`, #814): `g` and `g' = |H'|² + (H − p)·H''` written once over `Num`
    /// (`Foot`), read in intervals over each stretch. Each stretch read is the inverse stage's work
    /// (`util::meter`). `None` where the search gave up or the build stopped.
    pub fn feet(&self,p: V) -> Option<Vec<f64>> { self.feet_over(p,&[[0.,1.]]) }
    /// **The feet of `p` on the spine its nearest point of the pipe may stand about** (#798), and
    /// the two ends: `feet` over the stretches of the spine that can hold one, each a sixteenth of
    /// a turn at most. On a stretch of width `w` whose ends stand `d₀` and `d₁` from `p`, the spine
    /// keeps within `L = (d₀ + d₁ − s₁ w) / 2` and `U = (d₀ + d₁ + s₁ w) / 2` of it (its speed `s₁`),
    /// so every circle about it stands at least `max(L − r, r − U, 0)` from `p`; a stretch where
    /// that is farther than `p` stands from the circle at an end of some stretch is passed by, its
    /// feet no nearer than a point of the pipe already in hand. The pipe's nearest point is about
    /// one of these, as it is about one of `feet` — searched over the turn or so of the coil `p`
    /// stands beside, not all of them (a coil of six turns was searched whole at every point of its
    /// meetings traced, and a traced meeting with an end disc measured 50 times slower for it).
    pub fn nearest_feet(&self,p: V) -> Option<Vec<f64>> {
        let Carry::Screw {center,axis,angle,advance} = self.carry else { return None };
        let s1 = norm(self.carry.rate(self.frame.o));
        let n = ((16.*angle.abs()/std::f64::consts::TAU).ceil() as usize).max(1);
        // the spine's points a stretch apart, each the last screwed on by one stretch's turn (its
        // sine and cosine found once): each one's reach to `p`, and the nearest point of the pipe in
        // hand, the circles about them — how far `p` stands from one is its height off the circle's
        // plane, square to the spine there, and its reach in it against the radius
        let (sn,cs) = (angle/n as f64).dsin_cos();
        let rise = scale(axis,advance/n as f64);
        let (mut x,mut reach,mut best) = (self.frame.o,Vec::with_capacity(n+1),f64::INFINITY);
        for i in 0..=n {
            if i > 0 {
                let d = sub(x,center);
                x = add(add(center,add(add(scale(d,cs),scale(cross(axis,d),sn)),scale(axis,dot(axis,d)*(1.-cs)))),rise);
            }
            let d = sub(p,x);
            let (q,h) = (norm(d),dot(d,self.carry.rate(x))/s1);
            let rho = (q*q-h*h).max(0.).sqrt()-self.r;
            reach.push(q);
            best = best.min((rho*rho+h*h).sqrt());
        }
        // (a hair of slack: a foot at a stretch's end is read there again by the search)
        let slack = best+1e-9*(1.+best+self.r);
        let w = s1/n as f64;
        let can = |i: usize| {
            let sum = reach[i]+reach[i+1];
            let (lo,hi) = (0.5*(sum-w),0.5*(sum+w));
            (lo-self.r).max(self.r-hi).max(0.) <= slack
        };
        // each run of neighbouring stretches that can hold one, searched as one
        let mut runs = Vec::new();
        let mut i = 0;
        while i < n {
            if !can(i) { i += 1; continue }
            let mut j = i+1;
            while j < n && can(j) { j += 1 }
            runs.push([i as f64/n as f64,j as f64/n as f64]);
            i = j;
        }
        self.feet_over(p,&runs)
    }
    /// `feet` over each of `spans`, and the spine's two ends.
    fn feet_over(&self,p: V,spans: &[[f64;2]]) -> Option<Vec<f64>> {
        let Carry::Screw {..} = self.carry else { return None };
        // `g(v) = (x(v) − p) · x'(v)`, the spine `x` carried by the screw: written once over `Num`
        // (`Foot`), its value and rate enclosed over a stretch by the same formula in intervals
        let g = crate::util::isolate::Written(Foot::new(self.carry,self.frame.o,p));
        let mut out = vec![0.,1.];
        for &span in spans {
            let at = || (p,"a pipe's spine's feet".to_string());
            let roots = crate::util::isolate::roots_at(&crate::util::isolate::Slope,crate::util::meter::Stage::Inverse,&at,&g,span,1e-12,&|_| true).ok()?;
            out.extend(roots.into_iter().map(|x| x.at));
        }
        Some(out)
    }
    /// The screw that carries the pipe, a radian of turn at a time (its rise the pitch, a turn's
    /// rise over `2π`), its axis unit; `None` where it does not turn.
    pub fn radian(&self) -> Option<Carry> {
        let Carry::Screw {center,axis,angle,advance} = self.carry else { return None };
        let k = crate::util::space::normalised(axis)?;
        (angle != 0.).then(|| Carry::Screw {center,axis:k,angle:1.,advance:advance*dot(axis,k)/angle})
    }
    /// The point of the start's circle at its angle `θ` (its frame's `x` towards `y`), and its
    /// rate there.
    pub fn circle(&self,th: f64) -> (V,V) {
        let (s,c) = th.dsin_cos();
        (self.frame.at([self.r*c,self.r*s,0.]),self.frame.dir([-self.r*s,self.r*c,0.]))
    }
    /// How far the start's circle's centre stands from the screw's axis; `None` for no screw.
    pub(crate) fn offset(&self) -> Option<f64> {
        let Carry::Screw {center,axis,..} = self.carry else { return None };
        let k = crate::util::space::normalised(axis)?;
        let o = sub(self.frame.o,center);
        Some(norm(sub(o,scale(k,dot(o,k)))))
    }
    /// **How far round the screw's axis the pipe's circle reaches** either way from its centre, as
    /// an angle about the axis (the circle seen from the axis), or `None` where it reaches the axis
    /// or round it: then two of its points a turn apart along one helix are nearer than a turn.
    /// (The circle's offset from its centre, square to the axis, is at most `r` long.)
    pub fn spread(&self) -> Option<f64> {
        let d = self.offset()?;
        (self.r < d).then(|| (self.r/d).dasin())
    }
    /// **Where the pipe comes back onto itself** (#780 L1, X5: a ball screwed through more than a
    /// turn at a lead short of its diameter): the points `c(θ₁)` of the start's circle onto which
    /// the screw, turned on by `t` radians within `span`, carries a point `c(θ₂)` of the same circle
    /// — `c(θ₁) = S(t) c(θ₂)`, three equations in `(θ₁, θ₂, t)`. Each root is the foot of a helix
    /// along which the pipe's stretch at the screw's turn `φ` meets its stretch at `φ + t`: in the
    /// screw's helical coordinates `(ρ, ψ, ζ = z − κψ)` the screw is a shift in `ψ`, so two of the
    /// circle's points meet under it where they stand at one `ρ` and their `ζ` differ by a whole
    /// number of turns' rise, `t` then their `ψ` apart less those turns. Isolated by the Krawczyk
    /// operator over the system's Jacobian enclosed in intervals (`util::isolate::solve`, #814). The
    /// trivial roots (`t = 0`, `θ₁ = θ₂`, the pipe's own points) are kept
    /// out by `span`: the caller holds it clear of `[−2w, 2w]`, `w` the circle's `spread`, where only
    /// they and a fold would stand. `None` where the pipe's screw does not turn or the search gave
    /// up.
    pub fn returns(&self,span: [f64;2],tol: f64) -> Option<Vec<[f64;3]>> {
        let screw = self.radian()?;
        let at = |[th1,th2,t]: [f64;3]| { let (p,dp) = self.circle(th1); let (q,dq) = self.circle(th2); (p,dp,screw.at(q,t),screw.dir(dq,t)) };
        let f = |x: [f64;3]| -> ([f64;3],[[f64;3];3]) {
            let (p,dp,q,dq) = at(x);
            let dt = screw.rate(q);
            (std::array::from_fn(|i| p[i]-q[i]),std::array::from_fn(|i| [dp[i],-dq[i],-dt[i]]))
        };
        let reach = self.offset()?+self.r;
        // `F` and its Jacobian `[c'(θ₁), −S(t) c'(θ₂), −rate]` in intervals (#814)
        use crate::enclose::{conic_at,sub3,Carried};
        use crate::util::interval::Iv;
        let over = |b: &[[f64;2];3]| -> ([Iv;3],[[Iv;3];3]) {
            let [a,b,t] = b.map(|s| Iv::new(s[0],s[1]));
            let ((p,dp),(q,dq)) = (conic_at(&self.frame,self.r,self.r,a),conic_at(&self.frame,self.r,self.r,b));
            let screwed = Carried::new(&screw,t);
            let sq = screwed.at(q);
            let (rq,dt) = (screwed.dir(dq),screwed.rate(sq));
            (sub3(p,sq),std::array::from_fn(|i| [dp[i],-rq[i],-dt[i]]))
        };
        let sys = crate::util::isolate::Closures {at:&f,over:&over};
        let size = reach.max(1e-300);
        let width = tol*1e-2/size;
        let near = |x: [f64;3]| { let (p,_,q,_) = at(x); crate::util::space::distance(p,q) <= tol };
        let tau = std::f64::consts::TAU;
        let found = crate::util::isolate::solve::<3>(&sys,[[0.,tau],[0.,tau],span],width,&near).ok()?;
        // a root on the seam `θ = 0 = 2π` is found at both: once
        let apart = |a: f64,b: f64| { let d = (a-b).rem_euclid(tau); d.min(tau-d) };
        let mut out: Vec<[f64;3]> = Vec::new();
        for r in found {
            let x = [r.at[0].rem_euclid(tau),r.at[1].rem_euclid(tau),r.at[2]];
            if !out.iter().any(|y| apart(y[0],x[0])*self.r <= tol && apart(y[1],x[1])*self.r <= tol && (y[2]-x[2]).abs()*size <= tol) {
                out.push(x)
            }
        }
        Some(out)
    }
}

impl Blend {
    /// **A swept section's patch of its numbers**: the edge `a` over `ta`, its image `b` over `tb`
    /// carried back to the start, the carry, and whether the pair runs round once.
    pub fn of(a: Curve,ta: [f64;2],b: Curve,tb: [f64;2],carry: Carry,closed: bool) -> Blend {
        Blend {a,ta,b,tb,carry,closed,kept:BlendKept::default()}
    }
    /// Where, strictly inside its `u` from 0 to 1, either of its sections stops being smooth: each
    /// one's breaks (`Curve::breaks`) at its own fraction of `u`, in order, each once.
    pub(crate) fn breaks(&self) -> Vec<f64> {
        let mut out = Vec::new();
        for (c,t) in [(&self.a,self.ta),(&self.b,self.tb)] {
            let (lo,hi) = (t[0].min(t[1]),t[0].max(t[1]));
            out.extend(c.breaks([lo,hi]).into_iter().map(|k| (k-t[0])/(t[1]-t[0])).filter(|&u| u > 0. && u < 1.));
        }
        out.sort_by(f64::total_cmp);
        out.dedup();
        out
    }
    /// **The box the patch keeps within over the parameters `[u, v]`** (#847): a face's piece of a
    /// sheet, where the ring its whole sections turn in (`Surface::bounds_over`) stands for the
    /// whole sheet turned about its axis — a sliver of a cell beside a screwed edge's sheet read as
    /// a hundred millimetres across, its interior sought over all of that. `S(u, v)` carries a
    /// point between the sections' points at `u` (in the box of their stretches over the range,
    /// which is convex) by the screw at `v`: the turns over the range keep a box within the box of
    /// its corners' arcs (each turned box the hull of its corners turned), and the advance steps
    /// that along the axis. `None` for a range that is no range.
    fn bounds_reached(&self,[[u0,u1],[v0,v1]]: [[f64;2];2]) -> Option<Box3> {
        let Carry::Screw {center,axis,angle,advance} = self.carry else { return None };
        if ![u0,u1,v0,v1].iter().all(|x| x.is_finite()) || u0 > u1 || v0 > v1 { return None }
        let stretch = |t: [f64;2]| { let (a,b) = (t[0]+u0*(t[1]-t[0]),t[0]+u1*(t[1]-t[0])); [a.min(b),a.max(b)] };
        let mut sections = self.a.bounds(stretch(self.ta));
        widen(&mut sections,self.b.bounds(stretch(self.tb)));
        Some(screwed_over(center,axis,angle,advance,[v0,v1],sections))
    }
    /// Each section's point and rate at the fraction `u` of its run.
    pub(crate) fn ends(&self,u: f64) -> ((V,V),(V,V)) {
        (self.a.d1(self.ta[0]+u*(self.ta[1]-self.ta[0])),self.b.d1(self.tb[0]+u*(self.tb[1]-self.tb[0])))
    }
    /// **The patch's own size**: the diagonal of the box its two sections fill, before they are
    /// carried — what its sections are one by (`tolerance`), and its foot near by no more than
    /// (`reach`), wherever it stands. The sections' and not the whole sweep's: a wire's coil comes
    /// back within its pitch of itself however long it runs, and a tube is as thin as its section.
    /// A section's box is its own where that is a closed form or its poles' (a line, a conic, a
    /// spline); any other's (a traced one's box is a projection a chord, and this is asked at every
    /// foot) the box of its ends and its middle, no larger.
    fn size(&self) -> f64 {
        let section = |c: &Curve,t: [f64;2]| match c {
            Curve::Line {..} | Curve::Circle(..) | Curve::Ellipse(..) | Curve::BSpline(_) => c.bounds(t),
            _ => hull([t[0],0.5*(t[0]+t[1]),t[1]].map(|x| c.point(x))),
        };
        let mut sections = section(&self.a,self.ta);
        widen(&mut sections,section(&self.b,self.tb));
        diagonal(sections)
    }
    /// **The length the patch's foot is near by** (`NEAR`, `ON_PATCH`): its own size, and no more
    /// than a screw's rise a turn where one carries it. A section screwed round comes back within
    /// its pitch of itself however long the section is, and about the axis it twists within the
    /// rise a radian; read by the section alone, a long one screwed a fine lead kept a foot settled
    /// near a point a turn's part away from it (#1004: the screw's domain, its edges 116 long
    /// screwed thirty turns at a lead of 1, kept a stationary foot 0.099 off a point of its own
    /// rim, a tenth of the lead, and a thread with sharp crests that built was refused).
    pub(crate) fn reach(&self) -> f64 {
        let size = self.size();
        match self.carry {
            // (the axis a unit: `Carry::turn`'s)
            Carry::Screw {angle,advance,..} if angle != 0. && advance != 0. =>
                size.min((advance*std::f64::consts::TAU/angle).abs()),
            _ => size,
        }
    }
    /// `S`, `S_u`, `S_v`.
    pub fn d1(&self,[u,v]: Uv) -> (V,V,V) {
        let ((a,da),(b,db)) = self.ends(u);
        let p = add(scale(a,1.-v),scale(b,v));
        let pu = add(scale(da,(1.-v)*(self.ta[1]-self.ta[0])),scale(db,v*(self.tb[1]-self.tb[0])));
        let q = self.carry.at(p,v);
        (q,self.carry.dir(pu,v),add(self.carry.dir(sub(b,a),v),self.carry.rate(q)))
    }
    /// **`inverse` read cold** (#1038): as `inverse`, from no foot this thread found before — the
    /// foot a function of `p` and the patch alone, what a place is decided from
    /// (`query::Located::face_place`).
    pub(crate) fn inverse_cold(&self,p: V) -> Uv { self.nearest_from(p,self.inverse_from(p,false)) }
    /// **The parameters of the point of the patch nearest `p`** (#699): the foot its searches settle
    /// on (`foot`) where `p` is on the patch, and off it the nearest there is (`nearest::nearest`)
    /// — a grid's or a warm start's foot was not the nearest for a third of the points about one,
    /// by up to the patch's own size.
    pub fn inverse(&self,p: V) -> Uv { self.nearest_from(p,self.foot(p)) }
    /// The foot of `p` nearest it, from the foot `uv`.
    pub(crate) fn nearest_from(&self,p: V,uv: Uv) -> Uv {
        let d = crate::util::space::distance(self.d1(uv).0,p);
        // (a build past its budget searches no further, as `inverse_from`)
        if !d.is_finite() || crate::util::meter::stopped() { return uv }
        let size = self.reach_kept();
        // (a point of the patch, to the slack its search ends at)
        if d <= 1e-10*size { return uv }
        // (a ball's pipe is read off its spine, exactly, and a point of the spine is as near a whole
        // circle, which a search halves all along)
        if self.pipe_uv(p).is_some() { return uv }
        let tiles = self.kept.tiles.get(|| Tiles::alone(cut([0.,1.],SurfaceDefinition::breaks(self,0,[0.,1.])).into_iter().map(|u| [u,[0.,1.]]).collect()));
        nearest(self,p,(uv,d),tiles,size).at
    }
    /// `reach`, read once.
    fn reach_kept(&self) -> f64 { *self.kept.reach.get(|| self.reach()) }
    /// **The foot of `p` its searches settle on**, which off the patch need not be its nearest: what
    /// the side of the patch carried on past its edges is read from (`Surface::side`). Gauss–Newton from the last foot this
    /// thread found on it where that settles near `p` (a mesh asks of one corner after the next, as
    /// of a face family's wall); else from the nearest of a grid, `v` held to `[0, 1]` and `u` too
    /// unless the patch runs round.  A section screwed through more than a turn has a sheet for
    /// each turn, so beside the grid each `u`'s point is tried where the screw turns it to face `p`
    /// (`turned_to`): a grid spaced along `v` alone would start on the next turn of a coil as
    /// readily as on its own.
    pub(crate) fn foot(&self,p: V) -> Uv { self.inverse_from(p,true) }
    /// `foot`, from the last foot this thread found and keeping its own where `warmed`, from no
    /// foot found before and keeping none otherwise (`inverse_cold`).
    fn inverse_from(&self,p: V,warmed: bool) -> Uv {
        let key = crate::util::warm::key(&self.kept.own);
        let last = || if warmed { crate::util::warm::get(crate::util::warm::Kind::Blend,key) } else { None };
        // a build past its budget searches no further (#780 R3): the last foot found, or the patch's
        // middle, stands for it, and the build is refused by its budget whatever it makes of it
        if !crate::util::meter::charge(crate::util::meter::Stage::Inverse,1,|| (p,"a swept sheet's inverse".into())) {
            return last().unwrap_or([0.5,0.5])
        }
        // a level circle's sheet is read level with `p` first: a sheet thinner than the warm start's
        // reach (a round rim screwed a short lead) has its other side within it
        if let Some(uv) = self.level_circle_uv(p) { return self.newton(p,uv) }
        // a ball's pipe is read off its spine, exactly: no warm start, which may settle on a foot
        // on the far side of the tube or on the next turn of the coil, no search, and no polish
        // (Gauss–Newton from a far point's foot on an end circle, `v` held, swings `u` round it)
        if let Some(uv) = self.pipe_uv(p) { return uv }
        // a fitted section carried by its own carry is read off the motion's invariants (#880 Q1b),
        // before the warm start: on a sheet that comes back near itself, a warm foot settles on the
        // wrong stretch within the warm start's reach (on the leaning torus's sheet, 1.5e-2 off a
        // point of its own rim)
        // a line's patch turned no more than half a turn comes back near itself nowhere, so a foot
        // the last one's Newton settles on near `p` is its foot: read first, before the invariants'
        // search (a meeting's fit asks of points a difference's step apart, each searched afresh
        // at a second a meeting on a tapered thread's flank)
        if self.held_apart() {
            if let Some(uv) = last().map(|f| self.newton(p,f)).filter(|&uv| crate::util::space::distance(self.d1(uv).0,p) <= NEAR*self.reach()) {
                crate::util::warm::put(crate::util::warm::Kind::Blend,key,uv,p);
                return uv
            }
        }
        if let Some(uv) = self.carried_uv(p) {
            if warmed && self.held_apart() { crate::util::warm::put(crate::util::warm::Kind::Blend,key,uv,p) }
            return uv
        }
        let warm = last().map(|f| self.newton(p,f))
            .filter(|&uv| crate::util::space::distance(self.d1(uv).0,p) <= NEAR*self.reach());
        let uv = warm.or_else(|| self.from_level(p)).unwrap_or_else(|| self.searched(p));
        if warmed { crate::util::warm::put(crate::util::warm::Kind::Blend,key,uv,p) }
        uv
    }
    /// **Whether the patch is a line's carried so it comes back near itself nowhere**: its section
    /// one line, slid, or screwed through no more than half a turn — a tapered thread's flank, cut
    /// every half turn — so a foot near a point is the point's foot wherever Newton starts beside it.
    fn held_apart(&self) -> bool {
        matches!(self.a,Curve::Line {..}) && self.a == self.b && self.ta == self.tb
            && match self.carry { Carry::Line {..} => true,Carry::Screw {angle,..} => angle.abs() <= std::f64::consts::PI }
            // (a line square to a screw's axis is read level with `p` in closed form, `from_level`)
            && self.screwed_line().filter(ScrewedLine::level).is_none()
    }
    /// **`inverse` for a fitted section carried by its own carry, off the motion's invariants** (#880
    /// Q1b: a piece of a tool's contact carried over a roll, `contacts::carried`; and a line's, a
    /// tapered thread's flank, slid along itself as it is screwed, which a cold search read at a
    /// second a meeting): `S(u, v) = carry_v(a(u))`,
    /// and the carry leaves unchanged a point's shadow on the plane square to a slide, its radius and
    /// height about a turn's axis, and its radius and its height along the helix (`z − c φ`, `c` the
    /// rise a radian, modulo a turn's rise) about a screw's. So the point's `u` is where the section
    /// stands nearest it in those coordinates, sought along the section at eight points a span and
    /// closed on by golden section, and its `v` the height it is carried to (a turn's, the angle),
    /// then polished by Newton. A grid spaced along the section seeds a long section's foot on the
    /// wrong stretch of it (a torus's contact under a screw, one closed curve through both its seams,
    /// read sixteen points round). `None` for any other patch: a section of another kind, a line
    /// square to a screw's axis (`from_level`'s), or a blend between two curves.
    fn carried_uv(&self,p: V) -> Option<Uv> {
        let feet = self.carried_feet(p)?;
        feet.into_iter().map(|(_,_,uv)| (crate::util::space::distance(self.d1(uv).0,p),uv)).min_by(|x,y| x.0.total_cmp(&y.0)).map(|x| x.1)
    }
    /// **How far `p`'s path under this patch's carry stands from its section's paths**, in the carry's
    /// invariants (`carried_uv`): the least gap, and the `v` (unclamped) the section's nearest point is
    /// carried to to stand level with `p`. Two paths of one carry are one or apart: where the gap is
    /// nought, `p`'s path lies in the patch, shifted by that `v` along it; where it is not, it meets
    /// the patch nowhere. `None` for any patch `carried_uv` does not read.
    pub fn carried_gap(&self,p: V) -> Option<(f64,f64)> {
        self.carried_feet(p)?.into_iter().map(|(g,v,_)| (g,v)).min_by(|x,y| x.0.total_cmp(&y.0))
    }
    /// **The signed distance from `p` to the patch carried on, and its gradient** (`SurfaceDefinition::
    /// side`): for a section carried by its own carry (`carried_feet`'s), the surface the carry
    /// sweeps it into without end — a slide's extrusion, a turn's revolution, a screw's helicoid —
    /// read in the carry's invariants. The section's point nearest `p` there (its shadow on the plane
    /// square to a slide; its radius and height about a turn's axis; its radius and its height along
    /// the helix, `z − c φ`, modulo the screw's rise a turn) is carried to stand level with `p` — to
    /// `p`'s own height along a slide, to `p`'s own angle about a turn's or a screw's axis, the turn
    /// nearest `p`'s height — and the distance is `p`'s from the tangent plane there, along its normal
    /// `S_u × S_v`: `p`'s distance to the surface to first order, smooth wherever the nearest point
    /// in the invariants moves smoothly. A patch's own distance, read at its nearest point, jumps
    /// where that point passes from one edge of the patch to another (a tapered thread's flank cut
    /// every half turn, its wall posed against it at a roll's end: a seam the meeting's march laid a
    /// branch along, four thousand points that never settled). The section is held to its span.
    /// `None` for any patch `carried_feet` does not read, and for `p` on a turn's axis.
    pub fn side(&self,p: V) -> Option<(f64,V)> {
        if !matches!((&self.a,&self.b),(Curve::BSpline(_),Curve::BSpline(_)) | (Curve::Line {..},Curve::Line {..})) { return None }
        if self.ta != self.tb || self.a != self.b { return None }
        let (frame,lead,pitch) = match self.carry {
            Carry::Line {delta} => { if !(norm(delta) > 0.) { return None } (Frame::about([0.;3],delta),None,None) }
            Carry::Screw {angle,..} if angle == 0. => return None,
            Carry::Screw {center,axis,advance,..} if advance == 0. => (Frame::about(center,axis),None,None),
            Carry::Screw {center,axis,angle,advance} => {
                let lead = advance/angle;
                (Frame::about(center,axis),Some(lead),Some((std::f64::consts::TAU*lead).abs()))
            }
        };
        let slide = matches!(self.carry,Carry::Line {..});
        // a point's invariants, its height and its angle about the axis
        let read = |x: V| -> ([f64;2],f64,f64) {
            let l = frame.local(x);
            let angle = if slide { 0. } else { l[1].datan2(l[0]) };
            let held = if slide { [l[0],l[1]] } else { [l[0].dhypot(l[1]),lead.map_or(l[2],|c| l[2]-c*angle)] };
            (held,l[2],angle)
        };
        let (held,height,angle) = read(p);
        if !slide && !(held[0] > 0.) { return None }
        let gap = |x: V| -> f64 {
            let (h,..) = read(x);
            let mut d = h[1]-held[1];
            if let Some(pitch) = pitch { d = (d+0.5*pitch).rem_euclid(pitch)-0.5*pitch }
            (h[0]-held[0]).dhypot(d)
        };
        // each of the section's samples nearer than those beside it, closed on either side of it,
        // and the nearest so closed: a section may pass near itself in the invariants (a contact
        // curve screwed, two of its stretches 2e-4 apart there), and its nearest sample be beside
        // the stretch the point is not on — refined alone, a point of the patch read 1.5e-4 off
        let samples = carried_samples(self,&self.a,self.ta);
        let n = samples.len();
        let gaps: Vec<f64> = samples.iter().map(|x| gap(x.1)).collect();
        let mut least: Vec<usize> = (0..n).filter(|&k| (k == 0 || gaps[k] <= gaps[k-1]) && (k == n-1 || gaps[k] <= gaps[k+1])).collect();
        least.sort_by(|&x,&y| gaps[x].total_cmp(&gaps[y]));
        least.truncate(4);
        let span = self.ta[1]-self.ta[0];
        let closed = |k: usize| -> (f64,f64) {
            let (mut lo,mut hi) = (samples[k.saturating_sub(1)].0,samples[(k+1).min(n-1)].0);
            // (a line runs on past its span's ends, and so does the surface its carry makes: the
            // foot of a point beyond either is read there, not held at the end — held, the side's
            // value stayed small but its normal was the end's, and a rate read through it along a
            // wall's rim past a thread's flank was 3e-4 for nought, which its pose meeting divided
            // by the roll squared)
            if matches!(self.a,Curve::Line {..}) {
                if k == 0 { lo = samples[0].0-span }
                if k == n-1 { hi = samples[n-1].0+span }
            }
            let at = crate::util::roots::brent(&|t| gap(self.a.point(t)),lo.min(hi),lo.max(hi),1e-10*span.abs(),80,|_,_| false).at;
            (at,gap(self.a.point(at)))
        };
        let (t,_) = least.into_iter().map(closed).min_by(|x,y| x.1.total_cmp(&y.1))?;
        // **and settled to rounding, by Newton's steps on the gap's own rate**: a search on the gap's
        // value leaves the foot a ten-billionth of the section off, its distance right to the square of
        // that but its normal off by as much — and a reader dividing the normal's change by a short
        // step (`swept::contacts::pose_meeting`) had 2.8e-6 for nought at a double point of a twisted
        // duct's contact, its branch there ending beside the corner it leaves by
        let settled = |mut t: f64| -> f64 {
            let start = t;
            let (lo,hi) = if matches!(self.a,Curve::Line {..}) { (samples[0].0-span,samples[n-1].0+span) } else { (samples[0].0,samples[n-1].0) };
            let (lo,hi) = (lo.min(hi),lo.max(hi));
            for _ in 0..16 {
                let (x,d,_) = self.a.d2(t);
                let (l,e) = (frame.local(x),[dot(d,frame.x),dot(d,frame.y),dot(d,frame.z)]);
                let (h,..) = read(x);
                let mut r = [h[0]-held[0],h[1]-held[1]];
                if let Some(pitch) = pitch { r[1] = (r[1]+0.5*pitch).rem_euclid(pitch)-0.5*pitch }
                let rate = if slide { [e[0],e[1]] } else {
                    if !(h[0] > 0.) { return start }
                    [(l[0]*e[0]+l[1]*e[1])/h[0],e[2]-lead.map_or(0.,|c| c*(l[0]*e[1]-l[1]*e[0])/(h[0]*h[0]))]
                };
                let square = rate[0]*rate[0]+rate[1]*rate[1];
                if !(square > 0.) { return start }
                let next = (t-(r[0]*rate[0]+r[1]*rate[1])/square).clamp(lo,hi);
                let moved = (next-t).abs();
                t = next;
                if moved <= 1e-15*span.abs() { break }
            }
            // (the search's foot polished, not another's: past its own reach, Newton's went elsewhere)
            if (t-start).abs() <= 1e-6*span.abs() { t } else { start }
        };
        let t = settled(t);
        let (_,h,a) = read(self.a.point(t));
        // carried level with `p`
        let v = match self.carry {
            Carry::Line {delta} => (height-h)/norm(delta),
            Carry::Screw {angle: turn,advance,..} => {
                let tau = std::f64::consts::TAU;
                let base = (angle-a)/turn;
                let per = tau/turn.abs();
                // (the turn nearest `p`'s height along a screw; the one nearest the patch's run about
                // a turn)
                let m = if advance != 0. { ((height-h)/advance-base)/per } else { (0.5-base)/per };
                base+m.round()*per
            }
        };
        let (x,su,sv) = self.d1([(t-self.ta[0])/span,v]);
        let normal = crate::util::space::normalised(cross(su,sv))?;
        Some((dot(sub(p,x),normal),normal))
    }
    /// `carried_uv`'s feet of `p`: each seed's gap in the invariants, its `v` unclamped, and its
    /// parameters polished by Newton.
    fn carried_feet(&self,p: V) -> Option<Vec<(f64,f64,Uv)>> {
        // (a fitted section, or a line's: a tapered thread's flank, a line slid along itself as it
        // is screwed; a section of any other kind is read by the roads before this one)
        if !matches!((&self.a,&self.b),(Curve::BSpline(_),Curve::BSpline(_)) | (Curve::Line {..},Curve::Line {..})) { return None }
        // (a line square to the screw's axis is read level with `p` in closed form, `from_level`)
        if matches!(self.a,Curve::Line {..}) && self.screwed_line().filter(ScrewedLine::level).is_some() { return None }
        if self.ta != self.tb { return None }
        let shared = match (&self.a,&self.b) { (Curve::BSpline(x),Curve::BSpline(y)) => Arc::ptr_eq(x,y),(x,y) => x == y };
        if !shared {
            let near = tolerance(self.size());
            let same = |t: f64| crate::util::space::distance(self.a.point(t),self.b.point(t)) <= near;
            if ![self.ta[0],0.5*(self.ta[0]+self.ta[1]),self.ta[1]].into_iter().all(same) { return None }
        }
        // the carry's invariants: a slide's shadow on the plane square to it (its frame's x and y);
        // a turn's radius and height about its axis; a screw's radius and height along the helix,
        // the angle about the axis read for the turn or the height's lead
        let (frame,lead,pitch) = match self.carry {
            Carry::Line {delta} => { if !(norm(delta) > 0.) { return None } (Frame::about([0.;3],delta),None,None) }
            Carry::Screw {angle,..} if angle == 0. => return None,
            Carry::Screw {center,axis,advance,..} if advance == 0. => (Frame::about(center,axis),None,None),
            Carry::Screw {center,axis,angle,advance} => {
                let lead = advance/angle;
                (Frame::about(center,axis),Some(lead),Some((std::f64::consts::TAU*lead).abs()))
            }
        };
        let slide = matches!(self.carry,Carry::Line {..});
        // a point's invariant coordinates in the carry's frame, its height and its angle about the axis
        let read = |x: V| -> ([f64;2],f64,f64) {
            let l = frame.local(x);
            let angle = if slide { 0. } else { l[1].datan2(l[0]) };
            let held = if slide { [l[0],l[1]] } else { [(l[0]*l[0]+l[1]*l[1]).sqrt(),lead.map_or(l[2],|c| l[2]-c*angle)] };
            (held,l[2],angle)
        };
        let (held,height,angle) = read(p);
        let gap = |x: V| -> f64 {
            let (h,..) = read(x);
            let mut d = h[1]-held[1];
            if let Some(pitch) = pitch { d = (d+0.5*pitch).rem_euclid(pitch)-0.5*pitch }
            ((h[0]-held[0]).dpowi(2)+d*d).sqrt()
        };
        // along the section: eight points a span, sampled once a section (`carried_samples`); every
        // local least of the samples' gap a seed, the four least closed on (`roots::brent`), each
        // polished by Newton, and the nearest in space kept (a long section can come back near
        // itself in the invariants, its other stretch carried to another height)
        let samples = carried_samples(self,&self.a,self.ta);
        let gaps: Vec<f64> = samples.iter().map(|&(_,x)| gap(x)).collect();
        let n = gaps.len();
        let mut seeds: Vec<usize> = (0..n).filter(|&i| (i == 0 || gaps[i] <= gaps[i-1]) && (i+1 == n || gaps[i] <= gaps[i+1])).collect();
        seeds.sort_by(|&x,&y| gaps[x].total_cmp(&gaps[y]));
        seeds.truncate(4);
        let span = self.ta[1]-self.ta[0];
        let mut feet = Vec::with_capacity(seeds.len());
        for k in seeds {
            let (lo,hi) = (samples[k.saturating_sub(1)].0,samples[(k+1).min(n-1)].0);
            // (to a hundred-millionth of the section: Newton polishes it)
            let t = crate::util::roots::brent(&|t| gap(self.a.point(t)),lo,hi,1e-8*span.abs(),80,|_,_| false).at;
            let (_,h,a) = read(self.a.point(t));
            let v = match self.carry {
                Carry::Line {delta} => (height-h)/norm(delta),
                Carry::Screw {advance,..} if advance != 0. => (height-h)/advance,
                Carry::Screw {angle: turn,..} => {
                    // the turn from the section's point to `p`'s, the one in the patch's run nearest it
                    let tau = std::f64::consts::TAU;
                    let turns = (turn.abs()/tau).ceil() as i64+1;
                    (-turns..=turns).map(|m| (angle-a+tau*m as f64)/turn).min_by(|x,y| (x.clamp(0.,1.)-x).abs().total_cmp(&(y.clamp(0.,1.)-y).abs())).unwrap_or(0.)
                }
            };
            feet.push((gap(self.a.point(t)),v,self.newton(p,[(t-self.ta[0])/span,v.clamp(0.,1.)])));
        }
        Some(feet)
    }
    /// **`inverse` for a line square to a screw's axis, screwed** (`build::screwed`'s sheet): the
    /// screw lifts every point of the line alike, so the ruling level with `p` is at the `v` its
    /// height gives, and its point nearest `p` a point of the patch in closed form. Newton from
    /// there settles on a foot of the patch no farther than that start — for `p` nearer the sheet
    /// than its turns stand apart, its nearest — with no search. `None` for any other patch, or `p`
    /// level with none of its rulings.
    fn from_level(&self,p: V) -> Option<Uv> {
        let start = self.screwed_line().filter(ScrewedLine::level).and_then(|line| self.level_uv(&line,p))?;
        let start = [if self.closed { start[0] } else { start[0].clamp(0.,1.) },start[1]];
        let uv = self.newton(p,start);
        let far = |uv: Uv| crate::util::space::distance(self.d1(uv).0,p);
        // (no farther but by the rounding of the point's coordinates: from a start on `p` itself,
        // Newton's foot is as near, and may read a few units in their last place farther — #1004,
        // a point of the domain's rim refused so, and searched onto the next turn 0.63 off)
        (far(uv) <= far(start)*(1.+1e-12)+4.*f64::EPSILON*(1.+norm(p))).then_some(uv)
    }
    /// **The line this patch screws, where it is one** (`build::screwed`'s sheet: a line and its
    /// own image carried by a screw, so `S(u, v) = carry_v(p₀ + u Δ)`): the one reading every closed
    /// form of such a sheet starts from. Its image is read as the line itself where the two ends
    /// stand within rounding of its own.
    pub(crate) fn screwed_line(&self) -> Option<ScrewedLine> {
        let Carry::Screw {center,axis,angle,advance} = self.carry else { return None };
        let (Curve::Line {..},Curve::Line {..}) = (&self.a,&self.b) else { return None };
        let k = unit(axis);
        let (p0,p1) = (self.a.point(self.ta[0]),self.a.point(self.ta[1]));
        let near = tolerance(crate::util::space::distance(p0,p1));
        let same = |q: V,p: V| crate::util::space::distance(q,p) <= near;
        if angle == 0. || !same(self.b.point(self.tb[0]),p0) || !same(self.b.point(self.tb[1]),p1) { return None }
        Some(ScrewedLine {centre:center,axis:k,angle,rise:advance*dot(axis,k),p0,run:sub(p1,p0)})
    }
    /// The parameters of the point of a level line's ruling level with `p` nearest it: `v` from its
    /// height, `u` its foot along that ruling. `None` past the patch's `v`.
    fn level_uv(&self,line: &ScrewedLine,p: V) -> Option<Uv> {
        let v = line.v_at(p);
        if !(0.0..=1.0).contains(&v) { return None }
        let (s0,su,_) = self.d1([0.,v]);
        Some([dot(sub(p,s0),su)/dot(su,su),v])
    }
    /// **The parameters of a level circle's screwed sheet level with `p`** (a round rim under a
    /// screw, `build::screwed` of a disc, #721 F2c5): the circle square to the screw's axis rises
    /// alike all round, so the circle level with `p` is at the `v` its height gives, and the screw
    /// turned back from there brings `p` into the circle's own plane, where its angle is the `u` of
    /// the circle's point nearest it. `None` for any other patch, or `p` level with none of its
    /// circles.
    fn level_circle_uv(&self,p: V) -> Option<Uv> {
        let c = self.level_circle()?;
        let v = c.v_at(p);
        if !(0.0..=1.0).contains(&v) { return None }
        Some([self.u_round(&c.frame,sub(c.back(p,v),c.frame.o)),v])
    }
    /// The `u` of the point of a circle this patch screws that faces `d` (an offset from its centre,
    /// screwed back to the start's circle, whose frame is `f`) about it: its angle in the circle's
    /// plane, as a fraction of the edge's run.
    fn u_round(&self,f: &Frame,d: V) -> f64 {
        let th = dot(d,f.y).datan2(dot(d,f.x));
        ((th-self.ta[0]).rem_euclid(std::f64::consts::TAU)/(self.ta[1]-self.ta[0])).rem_euclid(1.)
    }
    /// The `u` of a circle's angle `θ` round it, its `ta` the circle's parameters: its parameter
    /// a turn or less on from `ta[0]`, over the span (past `1` beyond an arc's end).
    pub(crate) fn u_of_angle(&self,th: f64) -> f64 {
        let t = self.ta[0]+(th-self.ta[0]).rem_euclid(std::f64::consts::TAU);
        (t-self.ta[0])/(self.ta[1]-self.ta[0])
    }
    /// **The level circle this patch screws, where it is one** (`build::screwed` of a disc: a
    /// circle square to the screw's axis and its own image carried, `S(u, v) = carry_v(c + r (cos θ
    /// x + sin θ y))`), the one reading its closed forms start from: the meeting of its sheet with a
    /// line (`query`), with planes and cylinders along the axis (`ssi`), its inverse.
    pub(crate) fn level_circle(&self) -> Option<LevelCircle> {
        let Carry::Screw {center,axis,angle,advance} = self.carry else { return None };
        let (Curve::Circle(f,r),Curve::Circle(..)) = (&self.a,&self.b) else { return None };
        let k = unit(axis);
        if norm(cross(f.z,k)) > 1e-12 || angle == 0. || advance == 0. { return None }
        let near = tolerance(r.abs());
        let same = |q: V,x: V| crate::util::space::distance(q,x) <= near;
        let span = self.ta[1]-self.ta[0];
        if !(0..3).all(|i| same(self.b.point(self.tb[0]+(self.tb[1]-self.tb[0])*i as f64/2.),self.a.point(self.ta[0]+span*i as f64/2.))) { return None }
        Some(LevelCircle {centre:center,axis:k,angle,rise:advance*dot(axis,k),frame:*f,r:r.abs()})
    }
    /// **The pipe this patch is, where it is one** (`build::screwed` of a ball's great circle
    /// square to its centre's velocity: the side of the solid a ball sweeps under a screw, #721
    /// F2c5, #780 C1): a whole circle and its own image carried by a screw, square to its centre's
    /// velocity there, under a screw that climbs (a turn's is a torus's patch). The screw carries the
    /// circle's plane with the helix its centre runs along,
    /// so every carried circle stands square to that helix where it is, and the patch is the tube
    /// of the circle's radius about it. `None` for any other patch.
    pub fn pipe(&self) -> Option<Pipe> {
        let Carry::Screw {angle,advance,..} = self.carry else { return None };
        let (Curve::Circle(f,r),Curve::Circle(g,s)) = (&self.a,&self.b) else { return None };
        if !self.closed || angle == 0. || advance == 0. { return None }
        // the image carried back the circle itself, read off the two frames (asked at every inverse,
        // so no point of either circle is evaluated)
        let same = |q: V,x: V,scale: f64| crate::util::space::distance(q,x) <= tolerance(scale);
        let size = r.abs();
        if !(same(g.o,f.o,size) && same(g.x,f.x,1.) && same(g.y,f.y,1.) && (s-r).abs() <= tolerance(size) && self.ta == self.tb) { return None }
        let along = crate::util::space::normalised(self.carry.rate(f.o))?;
        (norm(cross(f.z,along)) <= 1e-9).then_some(Pipe {carry:self.carry,frame:*f,r:r.abs()})
    }
    /// **The parameters of a pipe's point nearest `p`, read off its spine** (#780 C1): the tube's
    /// normals all pass through the spine square to it, so each foot of `p` on the patch lies on
    /// the circle about a foot of `p` on the helix, or on an end circle (`Pipe::feet`); the circle's
    /// `v`, and its `u` the angle of `p` screwed back to the start's circle, in its plane. The
    /// nearest of them. `None` for any other patch, or where the spine's search gave up.
    fn pipe_uv(&self,p: V) -> Option<Uv> {
        let pipe = self.pipe()?;
        let (_,v,d) = pipe.nearest_feet(p)?.into_iter().map(|v| { let d = sub(pipe.back(p,v),pipe.frame.o); (pipe.off_back(d),v,d) })
            .min_by(|x,y| x.0.total_cmp(&y.0))?;
        Some([self.u_round(&pipe.frame,d),v])
    }
    /// `inverse` from the nearest of the grid and the turned points.
    fn searched(&self,p: V) -> Uv {
        const N: usize = GRID;
        let (ends,points) = self.grid();
        let (_,uv) = (0..=N).map(|i| {
            let u = i as f64/N as f64;
            let (d,v) = self.nearest_among(&points[i*(N+1)..(i+1)*(N+1)],ends[i],p,N);
            (d,[u,v])
        }).fold((f64::INFINITY,[0.;2]),|best,x| if x.0 < best.0 { x } else { best });
        self.newton(p,uv)
    }
    /// **The grid a cold search starts from, read once** (`searched`): the sections' points at each
    /// of `GRID + 1` steps of `u`, and the patch's at each of as many steps of `v` there, row by row
    /// — `nearest_v`'s samples, a function of the patch alone. Read again at every search, they
    /// were most of a threaded nut's cut, whose points far off a coil's sheet each searched it.
    fn grid(&self) -> &(Vec<(V,V)>,Vec<V>) {
        self.kept.grid.get(|| {
            let n = GRID;
            let ends: Vec<(V,V)> = (0..=n).map(|i| { let ((a,_),(b,_)) = self.ends(i as f64/n as f64); (a,b) }).collect();
            let points = ends.iter().flat_map(|&ab| (0..=n).map(move |j| self.point_between(ab,j as f64/n as f64))).collect();
            (ends,points)
        })
    }
    /// The seed along `v` for the point at `u` nearest `p`, and its distance: the nearest of `n + 1`
    /// samples along `v` and of the points where the screw turns it to face `p` (`turned_to`). A
    /// rail screwed many turns passes a pitch from `p` on each, and samples standing farther apart
    /// than that alone may seed the foot on another turn (#886).
    fn nearest_v(&self,u: f64,p: V,n: usize) -> (f64,f64) {
        // (the sections read at `u` once, and at each `v` the point alone: `d1`'s, to the bit, with
        // none of its rates — a coil's search read each sample's rates, three turns, and both
        // sections again)
        let ((a,_),(b,_)) = self.ends(u);
        let samples: Vec<V> = (0..=n).map(|j| self.point_between((a,b),j as f64/n as f64)).collect();
        self.nearest_among(&samples,(a,b),p,n)
    }
    /// `nearest_v` from its `n + 1` samples along `v` read beforehand, `(a, b)` the sections' points.
    fn nearest_among(&self,samples: &[V],(a,b): (V,V),p: V,n: usize) -> (f64,f64) {
        let mut best = (f64::INFINITY,0.);
        let turned = self.turned_to((a,b),p);
        for (j,&q) in samples.iter().enumerate() {
            let d = crate::util::space::distance(q,p);
            if d < best.0 { best = (d,j as f64/n as f64); }
        }
        for v in turned {
            let d = crate::util::space::distance(self.point_between((a,b),v),p);
            if d < best.0 { best = (d,v); }
        }
        best
    }
    /// The patch's point at `v` between the sections' points `(a, b)` at one `u`: `d1`'s `S`.
    fn point_between(&self,(a,b): (V,V),v: f64) -> V { self.carry.at(add(scale(a,1.-v),scale(b,v)),v) }
    /// Where along `v` a screw turns the section's point at one `u` to face `p` about its axis, the
    /// sections' points there `(a, b)`: every such `v` in `[0, 1]` (one a turn), none for a step
    /// along a line or a point on the axis.
    fn turned_to(&self,(a,b): (V,V),p: V) -> Vec<f64> {
        let Carry::Screw {center,axis,angle,..} = self.carry else { return Vec::new() };
        if !(angle.abs() > 0.) { return Vec::new() }
        // the angle about the axis read off the start's point (a seed only: where the section's
        // image differs from it, the turn of the point between them is near the screw's)
        let x = self.point_between((a,b),0.);
        let radial = |q: V| { let d = sub(q,center); sub(d,scale(axis,dot(d,axis))) };
        let (rx,rp) = (radial(x),radial(p));
        if !(norm(rx) > 0. && norm(rp) > 0.) { return Vec::new() }
        let phi = dot(axis,cross(rx,rp)).datan2(dot(rx,rp));
        let tau = std::f64::consts::TAU;
        let turns = (angle.abs()/tau).ceil() as i64+1;
        (-turns..=turns).map(|k| (phi+tau*k as f64)/angle).filter(|v| (0.0..=1.0).contains(v)).collect()
    }
    /// Gauss–Newton for the parameters of the patch's point nearest `p`, from `uv`.
    pub(crate) fn newton(&self,p: V,mut uv: Uv) -> Uv {
        for _ in 0..30 {
            let (x,su,sv) = self.d1(uv);
            let e = sub(x,p);
            let (a11,a12,a22) = (dot(su,su),dot(su,sv),dot(sv,sv));
            let (b1,b2) = (dot(su,e),dot(sv,e));
            let det = a11*a22-a12*a12;
            if !(det.abs() > 0.) { break }
            let (du,dv) = ((a22*b1-a12*b2)/det,(a11*b2-a12*b1)/det);
            let mut next = [uv[0]-du,(uv[1]-dv).clamp(0.,1.)];
            next[0] = if self.closed { next[0] } else { next[0].clamp(0.,1.) };
            let moved = (next[0]-uv[0]).abs().max((next[1]-uv[1]).abs());
            uv = next;
            if moved < 1e-15 { break }
        }
        // **settled with `v` held at the patch's edge, `u` polished alone there** (#880 Q1b S5): the
        // coupled step, clamped, stops where the clamp holds it, a point of a sheet's end rim where
        // its two rates nearly agree 3.8e-8 along the rim (a loop broken in its parameters at the
        // kernel's tolerance, the torus screwed through a rod); taken as the walk's every step, it
        // held other feet at the edge that the coupled step leaves for the inside (the box screwed
        // inside a rod, its tunnel's volume 0.015 off)
        if uv[1] <= 0. || uv[1] >= 1. {
            for _ in 0..30 {
                let (x,su,_) = self.d1(uv);
                let a11 = dot(su,su);
                if !(a11 > 0.) { break }
                let du = dot(su,sub(x,p))/a11;
                let u = if self.closed { uv[0]-du } else { (uv[0]-du).clamp(0.,1.) };
                let moved = (u-uv[0]).abs();
                uv[0] = u;
                if moved < 1e-15 { break }
            }
        }
        if self.closed { uv[0] = uv[0].rem_euclid(1.); }
        uv
    }
    pub(crate) fn moved(&self,m: &Rigid) -> Blend {
        Blend::of(self.a.moved(m),self.ta,self.b.moved(m),self.tb,self.carry.moved(m),self.closed)
    }
    /// **The patch reflected by the improper motion `m`**: its edges reflected, each at its own
    /// parameter, and its carry with them (`Carry::moved`), so its point at `(u, v)` is the
    /// reflection of the patch's there.
    pub(crate) fn reflected(&self,m: &Rigid) -> Result<Blend,crate::KernelError> {
        Ok(Blend::of(self.a.reflected(m)?,self.ta,self.b.reflected(m)?,self.tb,self.carry.moved(m),self.closed))
    }
    /// The length over which the patch turns appreciably: its edges' and, carried round an
    /// axis, the least distance of its sections from it.
    fn feature(&self) -> f64 {
        let edge = |c: &Curve| match c { Curve::Circle(_,r) => *r,Curve::BSpline(_) => least_radius(c),_ => f64::INFINITY };
        let mut f = edge(&self.a).min(edge(&self.b));
        if let Carry::Screw {center,axis,..} = self.carry {
            for k in 0..=8 { for j in 0..=2 {
                let x = self.d1([k as f64/8.,j as f64/2.]).0;
                f = f.min(norm(cross(sub(x,center),axis)));
            } }
        }
        let size = crate::util::space::distance(self.d1([0.,0.]).0,self.d1([1.,1.]).0)+crate::util::space::distance(self.d1([0.,1.]).0,self.d1([1.,0.]).0);
        f.min(size.max(f64::MIN_POSITIVE))
    }
}

/// **A line screwed** (`Blend::screwed_line`): the screw's centre and unit axis, its turn and its
/// rise along that axis over the patch's `v`, and the line's point at `u = 0` and its run to `u = 1`.
#[derive(Clone,Copy,Debug,PartialEq)]
pub(crate) struct ScrewedLine { pub centre: V,pub axis: V,pub angle: f64,pub rise: f64,pub p0: V,pub run: V }

impl ScrewedLine {
    /// Whether the line runs square to the axis, so the screw lifts every point of it alike and a
    /// point's ruling is the one level with it.
    pub(crate) fn level(&self) -> bool { self.rise != 0. && dot(self.run,self.axis).abs() <= 1e-12*norm(self.run) }
    /// The rise a radian of the turn.
    pub(crate) fn pitch(&self) -> f64 { self.rise/self.angle }
    /// The `v` of the ruling level with `p` (a level line's).
    pub(crate) fn v_at(&self,p: V) -> f64 { dot(sub(p,self.p0),self.axis)/self.rise }
    /// **The `u` of each helix the line's points trace at the distance `big` from the axis**: the
    /// screw keeps each point's distance, and the point at `u` stands `|w₀ + u w₁|` from it (`w₀`,
    /// `w₁` its start and run square to the axis), so the roots of `|w₀ + u w₁|² = big²` — two, one
    /// where the line passes that distance within `near` (the sheet touching the cylinder along that
    /// helix), or none. `None` for a line along the axis, at one distance all its length.
    pub(crate) fn helices_at(&self,big: f64,near: f64) -> Option<Vec<f64>> {
        let perp = |x: V| sub(x,scale(self.axis,dot(x,self.axis)));
        let (w0,w1) = (perp(sub(self.p0,self.centre)),perp(self.run));
        let qa = dot(w1,w1);
        if qa <= crate::util::part::PARALLEL_SQUARED*dot(self.run,self.run) { return None }
        // the line's point nearest the axis, and how far it passes it
        let u = -dot(w0,w1)/qa;
        let foot = norm(add(w0,scale(w1,u)));
        Some(if (foot-big).abs() <= near { vec![u] } else if foot > big { Vec::new() }
            else { let h = ((big-foot)*(big+foot)).sqrt()/qa.sqrt(); vec![u-h,u+h] })
    }
    /// The line's point at `u = 0` turned to `v`, about the centre (its rise left off), and its run
    /// turned likewise.
    pub(crate) fn turned(&self,v: f64) -> (V,V) {
        let t = self.angle*v;
        (Carry::turn(self.axis,t,sub(self.p0,self.centre)),Carry::turn(self.axis,t,self.run))
    }
}

/// **A plane's meeting with a sheet a line screws into** (`build::screwed`'s `Blend` of a line and
/// itself carried by a screw, `S(u, v) = carry_v(A₀ + u Δ)`), in closed form: the sheet's ruling at
/// `v` crosses the plane `n·x = h` where `α(v) + u β(v) = 0`, `α = n·S(0, v) − h` and
/// `β = n·S_u(v)`, so the curve is `S(−α/β, v)`, its parameter the sheet's `v`. Where `β` has a
/// root the ruling there runs parallel to the plane and the curve runs off to infinity — unless
/// the plane holds that ruling (`held`, their `v`s), where the sheet is tangent to the plane at one
/// point of it and the curve crosses the ruling there: about the nearest held ruling `α` and `β`
/// are read as their differences from it, each exact to rounding however near (`cos − 1` as
/// `−2 sin²`), so the curve runs through that point as smoothly as anywhere.
#[derive(Clone,Debug,PartialEq)]
pub struct SheetCut { pub blend: Arc<Blend>,pub n: V,pub h: f64,pub held: Vec<f64>,line: ScrewedLine,speed: f64,
    /// Its parts a search of its nearest point begins from (`SheetCut::inverse`), and those of the
    /// first stretch of it one is asked over, an edge's (`inverse_over`).
    tiles: crate::util::kept::Kept<Tiles<1>>,stretch: crate::util::kept::Kept<([f64;2],Tiles<1>)> }

impl SheetCut {
    /// The cut of `blend`'s sheet by the plane `n·x = h`, holding the rulings at `held`; `None`
    /// where the sheet is no screwed line's.
    pub fn new(blend: Arc<Blend>,n: V,h: f64,held: Vec<f64>) -> Option<SheetCut> {
        let line = blend.screwed_line()?;
        let mut cut = SheetCut {blend,n,h,held,line,speed:0.,tiles:Default::default(),stretch:Default::default()};
        cut.speed = cut.patch_speed();
        Some(cut)
    }
    /// **The curve's greatest speed where it stands on its patch** (`Curve::speed`; off it, it runs
    /// to infinity): read at even samples of its parameter and at samples over each stretch where
    /// it may stand on the sheet's `u` within `[−1, 2]` (`on_patch`) — beside a pole, where its
    /// ruling runs nearly parallel to the plane, its whole stretch on the patch can be a
    /// ten-thousandth of its parameter wide, no even sample on it, and its speed read as nought.
    fn patch_speed(&self) -> f64 {
        let speed = |v: f64| {
            let (u,du) = self.u(v);
            (-1.0..=2.).contains(&u).then(|| { let (_,su,sv) = self.blend.d1([u,v]); norm(add(scale(su,du),sv)) })
        };
        let even = (0..=64).map(|j| j as f64/64.);
        let stretches = self.on_patch([-1.,2.]);
        let within = stretches.iter().flat_map(|&[a,b]| (0..=16).map(move |j| a+(b-a)*j as f64/16.));
        even.chain(within).filter_map(speed).fold(0.,f64::max)
    }
    /// The curve's greatest speed where it stands on its patch (`patch_speed`).
    pub(crate) fn speed(&self) -> f64 { self.speed }
    /// The held ruling nearest `v`.
    fn nearest(&self,v: f64) -> Option<f64> { self.held.iter().copied().min_by(|a,b| (a-v).abs().total_cmp(&(b-v).abs())) }
    /// `α′` and `β′` at the ruling whose turned point and run are `(r, d)`.
    fn rates(&self,(r,d): (V,V)) -> (f64,f64) {
        let ScrewedLine {axis:k,angle,rise,..} = self.line;
        (dot(self.n,add(scale(cross(k,r),angle),scale(k,rise))),angle*dot(self.n,cross(k,d)))
    }
    /// `α`, `β` and their rates at `v`.
    pub(crate) fn coefficients(&self,v: f64) -> (f64,f64,f64,f64) {
        let ScrewedLine {centre,axis:k,angle,rise,..} = self.line;
        let n = self.n;
        let rd = self.line.turned(v);
        let (da,db) = self.rates(rd);
        match self.nearest(v) {
            Some(at) => {
                // a vector's turn by `t` less itself: (cos t − 1) w⊥ + sin t (k × w)
                let t = angle*(v-at);
                let (s,half) = (t.dsin(),(0.5*t).dsin());
                let less = |w: V| add(scale(sub(w,scale(k,dot(k,w))),-2.*half*half),scale(cross(k,w),s));
                let (r0,d0) = self.line.turned(at);
                (dot(n,less(r0))+dot(n,k)*rise*(v-at),dot(n,less(d0)),da,db)
            }
            None => (dot(n,add(add(centre,rd.0),scale(k,rise*v)))-self.h,dot(n,rd.1),da,db),
        }
    }
    /// `u(v) = −α/β` and its rate; at a held ruling, their limits.
    pub fn u(&self,v: f64) -> (f64,f64) {
        if let Some(at) = self.nearest(v).filter(|&at| (v-at).abs() <= 1e-7) {
            // α ≈ α₁ δ + α₂ δ²/2, β likewise: u ≈ −(α₁ + α₂ δ/2) / (β₁ + β₂ δ/2)
            let ScrewedLine {axis:k,angle,..} = self.line;
            let (r,d) = self.line.turned(at);
            let (a1,b1) = self.rates((r,d));
            let (a2,b2) = (angle*angle*dot(self.n,cross(k,cross(k,r))),angle*angle*dot(self.n,cross(k,cross(k,d))));
            let delta = v-at;
            return (-(a1+0.5*a2*delta)/(b1+0.5*b2*delta),-(a2*b1-a1*b2)/(2.*b1*b1))
        }
        let (a,b,da,db) = self.coefficients(v);
        (-a/b,-(da*b-a*db)/(b*b))
    }
    /// The sheet's `v` at `p`: a level line's, its height over the rise; else the sheet's inverse.
    pub(crate) fn v_of(&self,p: V) -> f64 { if self.line.level() { self.line.v_at(p) } else { self.blend.inverse(p)[1] } }
    /// The length of the line's run, `|Δ|`.
    pub(crate) fn run(&self) -> f64 { norm(self.line.run) }
    /// The `u` at which the ruling through `q` (a point of the sheet) passes it.
    pub(crate) fn rule_at(&self,q: V) -> f64 {
        let v = self.v_of(q);
        let (s0,su,_) = self.blend.d1([0.,v]);
        dot(sub(q,s0),su)/dot(su,su)
    }
    /// The curve's point at `v`.
    pub fn point(&self,v: f64) -> V { self.d1(v).0 }
    /// The screwed line whose sheet it cuts.
    pub(crate) fn line(&self) -> &ScrewedLine { &self.line }
    /// **The held ruling a line is**: the `v` of the ruling the plane holds that lies along the line
    /// through `p` along `d` (its points at `u = 0` and `u = 1` each within `tol` of it) — where the
    /// cut crosses that line, at `point(v)`, the one point the sheet touches the plane at along it.
    /// `None` where the line is no held ruling.
    pub(crate) fn held_along(&self,p: V,d: V,tol: f64) -> Option<f64> {
        let d = crate::util::space::normalised(d)?;
        let off = |q: V| { let w = sub(q,p); norm(sub(w,scale(d,dot(w,d)))) };
        self.held.iter().copied().find(|&at| {
            let (s0,su,_) = self.blend.d1([0.,at]);
            off(s0) <= tol && off(add(s0,su)) <= tol
        })
    }
    /// `C` and `C'` at `v`.
    pub(crate) fn d1(&self,v: f64) -> (V,V) {
        let (u,du) = self.u(v);
        let (q,su,sv) = self.blend.d1([u,v]);
        (q,add(scale(su,du),sv))
    }
    /// The curve moved by `m`.
    pub(crate) fn moved(&self,m: &Rigid) -> SheetCut { self.on(self.blend.moved(m),m) }
    /// The nearer of its places at `ts`, and how far off `p` it is.
    fn nearer(&self,[a,b]: [f64;2],p: V) -> ([f64;1],f64) {
        let far = |t: f64| { let d = crate::util::space::distance(self.point(t),p); if d.is_finite() { d } else { f64::MAX } };
        let (da,db) = (far(a),far(b));
        if da <= db { ([a],da) } else { ([b],db) }
    }
    /// Its parts over `[0, 1]`, as a search reads them.
    fn whole(&self) -> &Tiles<1> { self.tiles.get(|| Tiles::of(self,vec![[[0.,1.]]],self.blend.reach_kept())) }
    /// Its point nearest `p` over `t`, begun from the nearer end, `tiles` that stretch's.
    fn nearest_of(&self,t: [f64;2],p: V,tiles: &Tiles<1>) -> f64 {
        nearest(self,p,self.nearer(t,p),tiles,self.blend.reach_kept()).at[0]
    }
    /// The curve on its sheet's image `blend` under `m`: its plane and held rulings carried with it.
    fn on(&self,blend: Blend,m: &Rigid) -> SheetCut {
        let n = m.vector(self.n);
        let blend = Arc::new(blend);
        SheetCut {line:blend.screwed_line().expect("a screwed line moved is one"),blend,n,h:dot(n,m.point(scale(self.n,self.h))),held:self.held.clone(),
            speed:self.speed,tiles:Default::default(),stretch:Default::default()}
    }
}

/// **A fitted section's points, eight a span over `ta`, read once** (`Blend::carried_uv`): kept in
/// the patch whose section `spline` is, over its `ta` (`BlendKept`). A section's samples are a
/// function of the section: kept or read again, the same.
fn carried_samples<'b>(blend: &'b Blend,curve: &Curve,ta: [f64;2]) -> &'b [(f64,V)] {
    blend.kept.samples.get(|| {
        let mut ts = vec![ta[0]];
        for b in curve.breaks(ta).into_iter().chain(std::iter::once(ta[1])) {
            let a = *ts.last().unwrap();
            for k in 1..=8 { ts.push(a+(b-a)*k as f64/8.) }
        }
        ts.into_iter().map(|t| (t,curve.point(t))).collect()
    })
}

/// **A rail of a swept section's patch**: the patch at the fraction `u` of its edges as it is
/// carried, its parameter the patch's `v` over `[0, 1]` — a loft face's rail, a screwed line's
/// helix — a curve the patch makes, held as a definition (`geom::CurveDefinition`, #1083).
#[derive(Clone,Debug,PartialEq)]
pub struct Iso { pub blend: Arc<Blend>,pub u: f64,
    /// Its parts a search of its nearest point begins from.
    tiles: crate::util::kept::Kept<Tiles<1>> }

impl Iso {
    pub fn curve(blend: Arc<Blend>,u: f64) -> Curve { Defined::new(Iso {blend,u,tiles:Default::default()}).into() }
}

impl Shape<1> for Iso {
    fn at(&self,[t]: [f64;1]) -> (V,[V;1]) { let (x,_,d) = self.blend.d1([self.u,t]); (x,[d]) }
    fn second(&self,[t]: [f64;1]) -> [[V;1];1] { [[Shape::second(&*self.blend,[self.u,t])[1][1]]] }
    fn over(&self,[t]: [[f64;2];1]) -> Patch<1> { CurveDefinition::enclose(self,t) }
    fn bent(&self,[t]: [[f64;2];1]) -> Option<[[crate::enclose::I3;1];1]> {
        Some([[Shape::bent(&*self.blend,[[self.u;2],t])?[1][1]]])
    }
}

impl Iso {
    /// Its parts, as a search reads them.
    fn whole(&self) -> &Tiles<1> { self.tiles.get(|| Tiles::of(self,vec![[[0.,1.]]],self.blend.reach_kept())) }
}

impl CurveDefinition for Iso {
    fn kind(&self) -> &'static str { "iso" }
    fn whose(&self) -> &'static str { "a loft's rail's" }
    fn d2(&self,t: f64) -> (V,V,V) {
        // the second derivative by a central difference of the first, exact enough for the
        // curvature a sampler reads
        const H: f64 = 1e-5;
        let (b,u) = (&self.blend,self.u);
        let (x,_,d) = b.d1([u,t]);
        let (lo,hi) = ((t-H).max(0.),(t+H).min(1.));
        (x,d,scale(sub(b.d1([u,hi]).2,b.d1([u,lo]).2),1./(hi-lo)))
    }
    fn enclose(&self,t: [f64;2]) -> Patch<1> {
        let p = Enclosed::enclose(&*self.blend,[[self.u,self.u],t]);
        Patch {at:p.at,d:[p.d[1]],proved:p.proved}
    }
    fn domain(&self) -> Option<[f64;2]> { Some([0.,1.]) }
    fn period(&self) -> Option<f64> { None }
    fn breaks(&self,_ab: [f64;2]) -> Vec<f64> { Vec::new() }
    /// Its screw's turn, over its parameter's unit.
    fn turning(&self) -> f64 { match self.blend.carry { Carry::Screw {angle,..} => angle.abs(),Carry::Line {..} => 0. } }
    fn bounds(&self,[t0,t1]: [f64;2]) -> Box3 {
        let (b,u) = (&self.blend,self.u);
        match b.carry {
            Carry::Line {..} => hull([t0,t1].map(|v| b.d1([u,v]).0)),
            // before it is carried, the rail is the straight line between its sections
            Carry::Screw {center,axis,angle,advance} => {
                let ((a,_),(z,_)) = b.ends(u);
                screwed_over(center,axis,angle,advance,[t0,t1],hull([t0,t1].map(|v| add(scale(a,1.-v),scale(z,v)))))
            }
        }
    }
    fn speed(&self) -> f64 { (0..=64).map(|j| norm(self.blend.d1([self.u,j as f64/64.]).2)).fold(0.,f64::max) }
    // the nearest of samples along the rail and of the turns facing `p`, as the patch's `searched`
    // seeds each `u`, then Newton (#886), and the whole rail searched for a nearer (`nearest`, #699)
    fn inverse(&self,p: V) -> f64 {
        let t = newton(&|t| self.d2(t),p,self.blend.nearest_v(self.u,p,32).1,Some([0.,1.]));
        nearest(self,p,([t],crate::util::space::distance(self.point(t),p)),self.whole(),self.blend.reach_kept()).at[0]
    }
    fn foot_beside(&self,p: V,t: f64) -> f64 { crate::nearest::newton(self,p,[t],[[0.,1.]]).0[0] }
    fn passes(&self,p: V,reach: f64) -> Option<bool> {
        crate::nearest::passes(self,p,reach,([0.],crate::util::space::distance(self.point(0.),p)),self.whole(),self.blend.reach_kept())
    }
    fn moved(&self,m: &Rigid) -> Curve { Iso::curve(Arc::new(self.blend.moved(m)),self.u) }
    fn reflected(&self,m: &Rigid) -> Result<Curve,crate::KernelError> {
        Ok(Iso::curve(Arc::new(self.blend.reflected(m)?),self.u))
    }
    fn mapped(&self,a: &Affine) -> Option<(Curve,[f64;2])> {
        self.blend.mapped(a).map(|b| (Iso::curve(Arc::new(b),self.u),[1.,0.]))
    }
}

impl SheetCut {
    pub fn curve(self) -> Curve { Defined::new(self).into() }
}

impl Shape<1> for SheetCut {
    fn at(&self,[t]: [f64;1]) -> (V,[V;1]) { let (x,d) = self.d1(t); (x,[d]) }
    fn second(&self,[t]: [f64;1]) -> [[V;1];1] { [[CurveDefinition::d2(self,t).2]] }
    fn over(&self,t: [[f64;2];1]) -> Patch<1> { Enclosed::enclose(self,t) }
    /// `C″ = 2 u′ S_uv + u″ S_u + S_vv`, a ruled sheet's `S_uu` nought; none where the cut runs off, or
    /// beside a ruling the plane holds.
    fn bent(&self,[t]: [[f64;2];1]) -> Option<[[crate::enclose::I3;1];1]> {
        let (u,du,ddu) = self.u_second(t)?;
        let bx = [u.bounds()?,t];
        let [[_,uv],[_,vv]] = Shape::bent(&*self.blend,bx)?;
        let su = Shape::over(&*self.blend,bx).d[0];
        let two = du.times(2.);
        Some([[std::array::from_fn(|k| uv[k]*two+su[k]*ddu+vv[k])]])
    }
    fn off(&self,[t]: [[f64;2];1]) -> Option<(crate::enclose::I3,f64)> { self.runs_off(t) }
    fn halved_on(&self) -> bool { true }
}

impl CurveDefinition for SheetCut {
    fn kind(&self) -> &'static str { "sheet cut" }
    fn whose(&self) -> &'static str { "a screwed sheet's" }
    fn d2(&self,t: f64) -> (V,V,V) {
        // the second derivative by a central difference of the first, as a rail's
        const H: f64 = 1e-5;
        let (x,d) = SheetCut::d1(self,t);
        (x,d,scale(sub(SheetCut::d1(self,t+H).1,SheetCut::d1(self,t-H).1),0.5/H))
    }
    fn d1(&self,t: f64) -> (V,V) { SheetCut::d1(self,t) }
    fn point(&self,t: f64) -> V { SheetCut::point(self,t) }
    fn enclose(&self,t: [f64;2]) -> Patch<1> { Enclosed::enclose(self,[t]) }
    fn domain(&self) -> Option<[f64;2]> { Some([0.,1.]) }
    fn period(&self) -> Option<f64> { None }
    fn breaks(&self,_ab: [f64;2]) -> Vec<f64> { Vec::new() }
    /// The screw's turn, over its parameter's unit.
    fn turning(&self) -> f64 { self.line.angle.abs() }
    // the line's stretch the curve reaches over `[t0, t1]` (sampled, and grown by a quarter; the
    // whole line where a ruling there runs parallel to the plane), screwed
    fn bounds(&self,[t0,t1]: [f64;2]) -> Box3 {
        let ScrewedLine {centre,axis,angle,rise,p0,run} = self.line;
        let (lo,hi) = (0..=64).map(|j| self.u(t0+(t1-t0)*j as f64/64.).0)
            .fold((f64::INFINITY,f64::NEG_INFINITY),|(l,h),u| (l.min(u),h.max(u)));
        let wide = 1e6*(1.+norm(p0)/norm(run).max(1e-300));
        let (lo,hi) = if lo.is_finite() && hi.is_finite() && hi-lo <= wide { (lo-0.25*(hi-lo)-1e-9,hi+0.25*(hi-lo)+1e-9) } else { (-wide,wide) };
        screwed_over(centre,axis,angle,rise,[t0,t1],hull([add(p0,scale(run,lo)),add(p0,scale(run,hi))]))
    }
    // read over the sheet, where the curve stands on its patch (off it, it runs to infinity)
    fn speed(&self) -> f64 { SheetCut::speed(self) }
    /// **The nearest point of the cut over `[0, 1]`** (`nearest`, #699), begun from its nearer end:
    /// Newton's method from the sheet's own `v` at the point alone rested on another of the turns a
    /// cut runs through, or ran off where the cut does.
    fn inverse(&self,p: V) -> f64 {
        self.nearest_of([0.,1.],p,self.whole())
    }
    fn foot_beside(&self,p: V,t: f64) -> f64 { crate::nearest::newton(self,p,[t],[[0.,1.]]).0[0] }
    fn passes(&self,p: V,reach: f64) -> Option<bool> {
        crate::nearest::passes(self,p,reach,self.nearer([0.,1.],p),self.whole(),self.blend.reach_kept())
    }
    // (an edge's foot is asked for thousands of times over the one stretch, and a point whose whole
    // cut's foot stands past it was read against the stretch enclosed anew each time)
    fn inverse_over(&self,t: [f64;2],p: V) -> Option<f64> {
        let (of,tiles) = self.stretch.get(|| (t,Tiles::of(self,vec![[t]],self.blend.reach_kept())));
        (*of == t).then(|| self.nearest_of(t,p,tiles))
    }
    fn moved(&self,m: &Rigid) -> Curve { SheetCut::moved(self,m).curve() }
    fn reflected(&self,m: &Rigid) -> Result<Curve,crate::KernelError> {
        Ok(self.on(self.blend.reflected(m)?,m).curve())
    }
}

impl Blend {
    /// **`carry_v((1 − v) A(a₀ + u Δa) + v B(b₀ + u Δb))` read in series** (`jets`), of any
    /// coefficient: the edges' own, the carry's turn by Rodrigues' formula.
    fn series<C: crate::jets::Coef>(&self,u: crate::jets::S<C>,v: crate::jets::S<C>) -> Option<crate::jets::S3<C>> {
        use crate::jets::{curve,S,S3};
        use crate::util::interval::Num;
        let at = |t: [f64;2]| S::of(t[0])+u*(S::of(t[1])-S::of(t[0]));
        let (a,b) = (curve(&self.a,at(self.ta))?,curve(&self.b,at(self.tb))?);
        // (`a + v (b − a)`: in intervals it widens by the edges' difference, not their size)
        let p: S3<C> = std::array::from_fn(|k| a[k]+v*(b[k]-a[k]));
        Some(match self.carry {
            Carry::Line {delta} => std::array::from_fn(|k| p[k]+v.scaled(delta[k])),
            Carry::Screw {center,axis,angle,advance} => {
                let w: S3<C> = std::array::from_fn(|k| p[k]-S::of(center[k]));
                let along = w[0].scaled(axis[0])+w[1].scaled(axis[1])+w[2].scaled(axis[2]);
                let kw = crate::util::taylor::cross(crate::util::taylor::constant3(axis),w);
                let (s,c) = v.scaled(angle).sin_cos();
                std::array::from_fn(|k| {
                    let on = along.scaled(axis[k]);
                    S::of(center[k])+on+c*(w[k]-on)+s*kw[k]+v.scaled(advance).scaled(axis[k])
                })
            }
        })
    }
}

impl Shape<2> for Blend {
    fn at(&self,uv: Uv) -> (V,[V;2]) { let (x,a,b) = self.d1(uv); (x,[a,b]) }
    /// Its second partials in floats, as `second_over` writes them.
    fn second(&self,[u,v]: Uv) -> [[V;2];2] {
        let edge = |c: &Curve,t: [f64;2]| { let dt = t[1]-t[0]; let (x,d,dd) = c.d2(t[0]+u*dt); (x,scale(d,dt),scale(dd,dt*dt)) };
        let ((a,da,aa),(b,db,bb)) = (edge(&self.a,self.ta),edge(&self.b,self.tb));
        let between = |a: V,b: V| add(scale(a,1.-v),scale(b,v));
        let (uu,uv,pv) = (between(aa,bb),sub(db,da),sub(b,a));
        let turned = |d: V| self.carry.dir(d,v);
        let Carry::Screw {center,axis,angle,..} = self.carry else { return [[uu,uv],[uv,[0.;3]]] };
        let turn = |d: V| scale(cross(axis,d),angle);
        let about = turn(turned(sub(between(a,b),center)));
        let across = add(turned(uv),turn(turned(between(da,db))));
        [[turned(uu),across],[across,add(scale(turn(turned(pv)),2.),turn(about))]]
    }
    fn over(&self,bx: [[f64;2];2]) -> Patch<2> { self.enclosed_between(bx) }
    fn bent(&self,bx: [[f64;2];2]) -> Option<[[crate::enclose::I3;2];2]> {
        self.second_over(bx).map(|[a,b,c]| [[a,b],[b,c]])
    }
    /// How near `p`, carried back over the box's stretch of `v`, comes to the sections there
    /// (`BlendKept::cells`), its curves not read.
    fn clear(&self,[u,v]: [[f64;2];2],p: V) -> f64 {
        let cells = &self.sections().cells;
        let back = self.back(v,p);
        let from = cells.partition_point(|c| c.1[1] < u[0]);
        cells[from..].iter().take_while(|c| c.1[0] <= u[1]).map(|c| crate::enclose::apart(&c.2,&back)).fold(f64::INFINITY,f64::min)
    }
    /// **The parts whose sections come near `p`, carried back over their stretches**: a box of a coil's
    /// patch is as long as the stretch it is carried, one of its section as wide as the section, so the
    /// turns that pass far from `p` are told by carrying `p` back along them. The section (`Sections`)
    /// and the carry are halved together, whichever runs the wider in space, to a cell and a stretch
    /// no wider, or a 32nd of the section's size: a short section carried far nearly along itself is a
    /// strip its coarse boxes all slant across.
    fn near<'s>(&'s self,p: V,need: f64) -> Option<Vec<Named<'s,2>>> {
        let sections = self.sections();
        let far = match self.carry {
            Carry::Line {delta} => norm(delta),
            Carry::Screw {angle,advance,..} => advance.abs().max(angle.abs()*self.reach_kept()),
        };
        let room = 64.*f64::EPSILON*(norm(p)+need+far+self.reach_kept());
        let least = self.reach_kept()/32.;
        let wide = |x: &crate::enclose::I3| x.iter().map(|x| (x.hi()-x.lo()).dpowi(2)).sum::<f64>().sqrt();
        let run = |x: &[[f64;2];3]| x.iter().map(|x| (x[1]-x[0]).dpowi(2)).sum::<f64>().sqrt();
        let back = |v: [f64;2],kept: Option<&Stretch>| {
            let read = || crate::enclose::middle_turn(&self.carry,v);
            crate::enclose::carried_back(&self.carry,v,kept.map_or_else(read,|s| *s.turn.get(read)),p)
        };
        let mut need = need;
        let mut out: Vec<Named<'s,2>> = Vec::new();
        let whole = self.kept.stretches.get(Stretch::default);
        let first = back([0.,1.],Some(whole));
        let gapped = crate::enclose::apart;
        let mut left = vec![(gapped(&sections.all(),&first),(sections.over.len(),0),[0.,1.],first,Some(whole))];
        while let Some((at,(row,i),v,from,kept)) = left.pop() {
            if at >= need { continue }
            let (own,carried) = (wide(sections.of(row,i)),run(&from));
            let c = 0.5*(v[0]+v[1]);
            let mut two = Vec::with_capacity(2);
            // (far off, no finer than its box can matter to how far that is)
            if carried > own.max(least).max(at/4.) && c > v[0] && c < v[1] {
                let halves = kept.filter(|s| s.halves.held().is_some() || sections.room.take(HALVES)).map(|s| s.halves.get(Default::default));
                for (k,v) in [[v[0],c],[c,v[1]]].into_iter().enumerate() {
                    let kept = halves.map(|h| &h[k]);
                    let from = back(v,kept);
                    two.push((gapped(sections.of(row,i),&from),(row,i),v,from,kept));
                }
            } else if row > 0 {
                two.extend(sections.under(row,i).map(|i| (gapped(sections.of(row-1,i),&from),(row-1,i),v,from,kept)));
            } else {
                let cell = &sections.cells[i];
                // (a point of it is no farther than this, and nothing kept need be)
                need = need.min(at+own+carried+room);
                let slot = kept.filter(|s| s.parts.held().is_some() || sections.room.take(sections.cells.len())).map(|s| &s.parts.get(|| sections.cells.iter().map(|_| Default::default()).collect())[i]);
                out.push(Named {slot,of:cell.0,over:[cell.1,v],gap:at});
                continue;
            }
            // (the nearer last, so read first)
            two.sort_by(|a,b| b.0.total_cmp(&a.0));
            left.extend(two);
        }
        out.retain(|n| n.gap < need);
        out.sort_by(|a,b| b.gap.total_cmp(&a.gap));
        Some(out)
    }
}

impl Blend {
    /// `p` carried back over the stretch `v`, boxed.
    fn back(&self,v: [f64;2],p: V) -> [[f64;2];3] {
        crate::enclose::carried_back(&self.carry,v,crate::enclose::middle_turn(&self.carry,v),p)
    }
    /// The section's edges over the stretch `u`, where that is one of its cells or a half of a half of
    /// one, and there is room to keep it.
    fn arcs(&self,u: [f64;2]) -> Option<&Arcs> {
        let sections = self.sections();
        let mut at = sections.arcs.get(sections.arcs.partition_point(|a| a.u[1] <= u[0]))?;
        while at.u != u {
            if u[0] < at.u[0] || u[1] > at.u[1] || u[0] == u[1] { return None }
            let c = 0.5*(at.u[0]+at.u[1]);
            let k = if u[1] <= c { 0 } else if u[0] >= c { 1 } else { return None };
            if at.halves.held().is_none() && !sections.room.take(HALVES) { return None }
            at = &at.halves.get(|| Box::new([Arcs::new([at.u[0],c]),Arcs::new([c,at.u[1]])]))[k];
        }
        Some(at)
    }
    /// Its two edges over the stretch `u` between two of its breaks, enclosed.
    pub(crate) fn edges_over(&self,u: [f64;2]) -> [Patch<1>;2] {
        let read = || {
            let [ta,tb] = self.stretches(u);
            let a = self.a.enclose([ta]);
            [a,if self.one_edge() { a } else { self.b.enclose([tb]) }]
        };
        self.arcs(u).map_or_else(read,|arcs| *arcs.at.get(read))
    }
    /// Their second rates there.
    pub(crate) fn edges_bent(&self,u: [f64;2]) -> Option<[crate::enclose::I3;2]> {
        let read = || {
            let ([ta,tb],[a,b]) = (self.stretches(u),self.edges_over(u));
            let aa = crate::enclose::curve_second(&self.a,ta,&a)?;
            Some([aa,if self.one_edge() { aa } else { crate::enclose::curve_second(&self.b,tb,&b)? }])
        };
        self.arcs(u).map_or_else(read,|arcs| *arcs.second.get(read))
    }
    /// Whether its section is one curve, not two joined.
    fn one_edge(&self) -> bool { self.a == self.b && self.ta == self.tb }
    /// `cells`, read once, and the boxes over them.
    fn sections(&self) -> &Sections {
        self.kept.cells.get(|| {
            let cells = self.cells(&cut([0.,1.],SurfaceDefinition::breaks(self,0,[0.,1.])));
            let mut over: Vec<Vec<crate::enclose::I3>> = Vec::new();
            let mut row: Vec<crate::enclose::I3> = cells.iter().map(|c| c.2).collect();
            while row.len() > 1 {
                row = row.chunks(2).map(|two| two.iter().copied().reduce(crate::enclose::hull3).expect("one at least")).collect();
                over.push(row.clone());
            }
            Sections {arcs:cells.iter().map(|c| Arcs::new(c.1)).collect(),cells,over,room:crate::util::kept::Room::new(SLOTS)}
        })
    }
}

impl SurfaceDefinition for Blend {
    /// `carry_v((1 − v) A(a₀ + u Δa) + v B(b₀ + u Δb))` read in series (`Blend::series`).
    fn jet(&self,u: crate::jets::M,v: crate::jets::M) -> Option<crate::jets::M3> { self.series(u,v) }
    fn jet_at(&self,u: crate::jets::S<f64>,v: crate::jets::S<f64>) -> Option<crate::jets::S3<f64>> {
        self.series(u,v)
    }
    fn kind(&self) -> &'static str { "blend" }
    fn d1(&self,uv: Uv) -> (V,V,V) { Blend::d1(self,uv) }
    fn enclose(&self,over: [[f64;2];2]) -> Patch<2> { Enclosed::enclose(self,over) }
    fn domain(&self) -> [[f64;2];2] { [[0.,1.],[0.,1.]] }
    fn periods(&self) -> [Option<f64>;2] { [self.closed.then_some(1.),None] }
    // its edges break at their knots, each at its own fraction of `u`
    fn breaks(&self,k: usize,span: [f64;2]) -> Vec<f64> {
        if k != 0 { return Vec::new() }
        let mut out = Blend::breaks(self);
        out.retain(|&u| u > span[0].min(span[1]) && u < span[0].max(span[1]));
        out
    }
    fn ruled(&self) -> bool { matches!(self.carry,Carry::Line {..}) }
    // what its patch reaches as the screw carries its sections, and within that what the range
    // reaches of it (`bounds_reached`)
    fn bounds(&self,range: [[f64;2];2]) -> Box3 {
        let mut sections = self.a.bounds(self.ta);
        widen(&mut sections,self.b.bounds(self.tb));
        let patch = match self.carry {
            Carry::Screw {center,axis,angle,advance} => screwed_over(center,axis,angle,advance,[0.,1.],sections),
            Carry::Line {..} => unreachable!("a blend carried along a line is ruled"),
        };
        // both bound the face, so their common part does
        self.bounds_reached(range).map_or(patch,|part| common(part,patch))
    }
    fn feature(&self) -> f64 { Blend::feature(self) }
    fn reach(&self) -> f64 { self.reach_kept() }
    fn newton(&self,p: V,hint: Uv) -> Uv { Blend::newton(self,p,hint) }
    fn inverse(&self,p: V) -> Uv { Blend::inverse(self,p) }
    fn inverse_cold(&self,p: V) -> Uv { Blend::inverse_cold(self,p) }
    fn foot(&self,p: V) -> Uv { Blend::foot(self,p) }
    fn side(&self,p: V) -> Option<(f64,V)> { Blend::side(self,p) }
    fn moved(&self,m: &Rigid) -> DefinedSurface { DefinedSurface::new(Blend::moved(self,m)) }
    fn reflected(&self,f: &Frame,m: &Rigid) -> Result<(Surface,bool),crate::KernelError> {
        Ok((Surface::Defined(f.moved(m).rehanded(false).0,DefinedSurface::new(Blend::reflected(self,m)?)),false))
    }
    fn mapped(&self,a: &Affine) -> Option<DefinedSurface> { Blend::mapped(self,a).map(DefinedSurface::new) }
    // a draft's offset is a draft (`drafts::Draft`): the blend of its sections moved on (its
    // frame kept at its near section's ordinate, as `build::drafted` places it)
    fn parallel(&self,f: &Frame,d: f64) -> Option<Surface> {
        let from = crate::drafts::Draft::of(self)?;
        let to = from.offset(d)?;
        let o = add(f.o,scale(f.z,to.ends[0][0]-from.ends[0][0]));
        Some(Surface::Defined(Frame {o,..*f},DefinedSurface::new(to.blend()?)))
    }
    fn has_parallel(&self) -> bool { crate::drafts::Draft::of(self).is_some() }
}
