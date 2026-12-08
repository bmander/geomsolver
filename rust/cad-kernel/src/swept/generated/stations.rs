//! **The rack's road charted by the thread's stations** (brep-bench's helicon face gear): where a
//! face of the thread has points that touch at no instant of the turn's window, or a fan lies on
//! the two rays outside its faces' instants, or a line of the thread slides along itself at every
//! instant (the premises of the chart over the screw's turn, `touching`), the same sheets are
//! charted by **the station** — how far along the thread's axis the contact stands, which the
//! reach bounds.
//!
//! **A station is a closed form.** Under the rack's motion `M(t) = O(t)⁻¹ · slide(t δ)` a point `x`
//! of the endless thread stands at the station `σ = a(x) + δ t` at the instant `t`, `a(x)` its own
//! place along the axis. Read at the station rather than the instant, `n · V` no longer depends on
//! where along the axis the point is — moving it along the axis moves its instant to the same
//! station with it — and the screw turns the point and its normal together, so over the screw's
//! turn `φ` at one place across a generator it is a wave, `A cos φ + B sin φ + C` (`Wave`), for any
//! pair of axes: `n · (ẑ × R x) = ẑ · R (x × n)` turns with the screw. Its two roots in a period are
//! the two turns at which that generator's point touches at `σ`, one where `n · V` falls through
//! nought and one where it rises (`Branch`), each a branch of the face's contact at the station; a
//! point whose `n · V` vanishes at every instant (the helicon's crest along its lowest line, `C`
//! nought and the roots its two lines square to the motion) is a root like any other, and its sheet
//! — the line slid along itself, each tooth space's flat floor — charted like any other.
//!
//! **A row is the contact at one station**: a closed curve round the thread, each face's branch
//! from corner to corner and each convex corner's fan between two roots there (`Rows::fan_from`) —
//! the corner turned from one root the way its two faces' `n · V` differ in sign, to the first root
//! ahead of either face's: the next face's (the curve going on round the section) or its own face's
//! other branch (the curve turning back along it, that face read the other way, `Piece::Face`'s
//! `rev`). The pieces reaching the reach at some station in a run round that curve are one
//! candidate, each piece's sheet its points carried to the station (`σ` fixed, so a row stays
//! within the thread's reach of its axis: no sheet runs off), its rails the corners' points, fitted
//! on one grid of stations (`fit::fitted`). The run's shape — each face's branch and way, each
//! fan's ends — is read at the middle station and held at every row: where it changes across the
//! stations the chart refuses by name.
//!
//! **A run's two outer ends are cut where they leave the reach** (`Joint`): past the run, a face
//! or a fan may fold, turn back or run round the thread far from the blank; each outer end is read
//! inward to where the piece first stands within one boundary of the reach grown a little (its top
//! or bottom, its outer cylinder or its hole's: the one every station's end stands past, keeping
//! least of the piece) and cut there — a smooth curve on the sheet, its net's last row, all of the
//! piece cut off past that boundary and so outside the reach, wherever the rail it runs from
//! stands. Where no boundary does, the end is the piece's own (a root at a corner, outside the
//! reach at every station). A run may be a lone fan (the crest's corner where neither face beside
//! it reaches), cut at either end.
//!
//! The stations reach only where the thread's band meets the reach (`Thread::stretches`), within
//! its length, so a sheet ends at the stretch's ends a little past them, outside the reach; and
//! within it the slid thread exists (`Thread::ends_clear`).
use super::{Generated,Rack,Thread,unfitted};
use super::super::closed::Unbuilt;
use super::super::fit::{fitted,Chart};
use super::super::trim::Reach;
use crate::geom::off_axis;
use crate::topo::Brep;
use crate::util::space::{cross,dot,norm,scale,sub,unit};
use std::f64::consts::{FRAC_PI_2,PI,TAU};

type V = [f64;3];

/// Which root of a wave: `1` where `n · V` falls through nought as the screw turns on, `-1` where
/// it rises.
type Branch = i8;

/// **`n · V` at one station over the screw's turn** at one place across a generator:
/// `a cos φ + b sin φ + c`.
#[derive(Clone,Copy,Debug)]
struct Wave { a: f64,b: f64,c: f64 }

impl Wave {
    fn at(&self,phi: f64) -> f64 { self.a*phi.cos()+self.b*phi.sin()+self.c }
    fn size(&self) -> f64 { self.a.abs()+self.b.abs()+self.c.abs() }
    /// Its root on `branch`, in no particular period; None where it has none (its swing short of
    /// nought) or its two roots stand within `FOLD` of one another (the contact folding there).
    fn root(&self,branch: Branch) -> Option<f64> {
        let r = self.a.hypot(self.b);
        if !(r > 0.) { return None }
        let q = -self.c/r;
        if !(q.abs() < 1.) { return None }
        let half = q.acos();
        if half < FOLD || PI-half < FOLD { return None }
        Some(self.b.atan2(self.a)+branch as f64*half)
    }
}

/// How near a wave's two roots may stand (half their gap, radians) before its contact is read as
/// folding there.
const FOLD: f64 = 1e-4;

/// `phi` moved by whole turns to stand nearest `near`.
fn nearest(phi: f64,near: f64) -> f64 { phi+TAU*((near-phi)/TAU).round() }

/// Which face beside a corner: the one before it (at its generator's end) or the one after it (at
/// its generator's start).
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
enum Side { Before,After }

/// A face's contact at a corner: the face beside it on `side`, on `branch`.
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
struct End { corner: usize,side: Side,branch: Branch }

/// A piece of the contact at a station, in the order the run goes: face `k`'s branch, from its
/// generator's start to its end or (`rev`) back; or corner `c`'s fan, the corner turned `way` (±1)
/// from one face's root to another's — either end None where the piece ends the run and runs on
/// past it (`Joint`).
#[derive(Clone,Copy,Debug,PartialEq)]
enum Piece { Face { k: usize,branch: Branch,rev: bool },Fan { c: usize,from: Option<End>,to: Option<End>,way: i8 } }

/// The thread and its rack, read at stations.
struct Rows<'a> { thread: &'a Thread,rack: &'a Rack }

impl Rows<'_> {
    fn m(&self) -> usize { self.thread.generators.len() }
    /// The instant at which the endless thread's point `x` stands at station `sigma`.
    fn time(&self,x: V,sigma: f64) -> f64 { (sigma-dot(sub(x,self.thread.centre),self.thread.axis))/self.rack.delta }
    /// `x` carried to the station `sigma`: the sheet's point.
    fn carried(&self,x: V,sigma: f64) -> Result<V,Unbuilt> { self.rack.carried(x,self.time(x,sigma)) }
    /// `n · V` at the point `x` (outward normal `n`) when it stands at `sigma`.
    fn rate(&self,x: V,n: V,sigma: f64) -> f64 {
        let t = self.time(x,sigma);
        let [(a,wa),(b,wb)] = &self.rack.ends;
        let (fa,fb) = (dot(n,wa.velocity(x)),dot(n,wb.velocity(x)));
        fa+(t-a)*(fb-fa)/(b-a)
    }
    /// The wave of generator `k`'s point at `w` across it, at station `sigma`, read at four turns
    /// a quarter apart; None where the four are no wave.
    fn wave(&self,k: usize,w: f64,sigma: f64) -> Option<Wave> {
        let g = |phi: f64| { let (x,_,n) = self.thread.at(k,w,phi); self.rate(x,n,sigma) };
        let (g0,g1,g2,g3) = (g(0.),g(FRAC_PI_2),g(PI),g(-FRAC_PI_2));
        let wave = Wave {a:0.5*(g0-g2),b:0.5*(g1-g3),c:0.5*(g0+g2)};
        let size = g0.abs()+g1.abs()+g2.abs()+g3.abs();
        ((0.5*(g1+g3)-wave.c).abs() <= 1e-9*size).then_some(wave)
    }
    /// The root of generator `k`'s wave at `w` on `branch` at `sigma`.
    fn root(&self,k: usize,w: f64,branch: Branch,sigma: f64) -> Result<f64,Unbuilt> {
        self.wave(k,w,sigma).and_then(|x| x.root(branch)).ok_or_else(|| changed(sigma,"a face's contact folds or is lost"))
    }
    /// The face beside corner `c` on `side`, and where along its generator the corner is.
    fn beside(&self,c: usize,side: Side) -> (usize,f64) {
        match side { Side::Before => ((c+self.m()-1)%self.m(),1.),Side::After => (c,0.) }
    }
    fn end_wave(&self,c: usize,side: Side,sigma: f64) -> Result<Wave,Unbuilt> {
        let (k,w) = self.beside(c,side);
        self.wave(k,w,sigma).ok_or_else(|| changed(sigma,"no wave"))
    }
    fn end_root(&self,end: End,sigma: f64) -> Result<f64,Unbuilt> {
        self.end_wave(end.corner,end.side,sigma)?.root(end.branch).ok_or_else(|| changed(sigma,"a face's contact at a corner folds or is lost"))
    }
    /// Whether corner `k` is convex: the face it starts leaving it behind the face before it.
    fn convex(&self,k: usize) -> bool {
        let before = self.thread.at((k+self.m()-1)%self.m(),1.,0.).2;
        dot(before,self.thread.at(k,0.,0.).1) < 0.
    }
    /// **The fan from `start`**, a face's root at its corner, at `sigma`: the corner turned from it
    /// the way the two faces' `n · V` differ in sign — the face's falling or rising through its
    /// root, the other's sign there — to the first root ahead of either face's, and how far (None
    /// where neither has one ahead within a turn). None where the corner is concave (its faces'
    /// sheets crossing, no fan between them).
    fn fan_from(&self,start: End,sigma: f64) -> Result<Option<(i8,Option<(End,f64)>)>,Unbuilt> {
        let c = start.corner;
        if !self.convex(c) { return Ok(None) }
        let other = match start.side { Side::Before => Side::After,Side::After => Side::Before };
        let (own,them) = (self.end_wave(c,start.side,sigma)?,self.end_wave(c,other,sigma)?);
        let e = own.root(start.branch).ok_or_else(|| changed(sigma,"a face's contact at a corner folds or is lost"))?;
        let g = them.at(e);
        if !(g.abs() > 1e-12*them.size()) { return Err(changed(sigma,"a fan of no width")) }
        let way = (start.branch as f64*g.signum()) as i8;
        let ahead = |phi: f64| (way as f64*(phi-e)).rem_euclid(TAU);
        let hits = [1,-1].into_iter().filter_map(|b: Branch| them.root(b).map(|x| (End {corner:c,side:other,branch:b},ahead(x))))
            .chain(own.root(-start.branch).map(|x| (End {corner:c,side:start.side,branch:-start.branch},ahead(x))));
        Ok(Some((way,hits.filter(|h| h.1 > 0.).min_by(|x,y| x.1.total_cmp(&y.1)))))
    }
    /// The fan ending at `end`, read from it: its way from the root before it, the root before it
    /// and how far back (`fan_from` read backwards).
    fn fan_to(&self,end: End,sigma: f64) -> Result<Option<(i8,Option<(End,f64)>)>,Unbuilt> {
        Ok(self.fan_from(end,sigma)?.map(|(way,hit)| (-way,hit)))
    }
}

impl Piece {
    /// The face piece leaving corner `end` along the face beside it, going on round from there.
    fn face_from(end: End,m: usize) -> Piece {
        match end.side { Side::After => Piece::Face {k:end.corner,branch:end.branch,rev:false},
            Side::Before => Piece::Face {k:(end.corner+m-1)%m,branch:end.branch,rev:true} }
    }
    /// The face piece arriving at corner `end` along the face beside it.
    fn face_to(end: End,m: usize) -> Piece {
        match end.side { Side::Before => Piece::Face {k:(end.corner+m-1)%m,branch:end.branch,rev:false},
            Side::After => Piece::Face {k:end.corner,branch:end.branch,rev:true} }
    }
    /// A face piece's ends at its corners: where it starts, then where it ends.
    fn face_ends(&self,m: usize) -> [End;2] {
        let Piece::Face {k,branch,rev} = *self else { unreachable!("a face") };
        let (s,e) = (End {corner:k,side:Side::After,branch},End {corner:(k+1)%m,side:Side::Before,branch});
        if rev { [e,s] } else { [s,e] }
    }
}

fn changed(sigma: f64,why: &str) -> Unbuilt {
    unfitted(&format!("the contact at station {sigma:.6} changes shape across the stations ({why})"))
}

/// **Where a run's ending piece is cut** (see the module): the boundary of the reach, grown
/// (`OUT`), it crosses, as a level that is positive past it.
#[derive(Clone,Copy,Debug)]
enum Joint { Top,Bottom,Outer,Hole }

/// How far past the reach a run's ending piece is cut: past its ends by this part of its span, past
/// its cylinders by this part of their radii — no round numbers.
const OUT: [f64;2] = [0.0213,0.0103];
/// On how many steps across an ending piece its joint is first sought.
const RANGED: usize = 64;
/// The share of an ending piece kept beside its rail at most where the rest of it is cut off.
const KEEP: f64 = 1./64.;

/// The reach's frame and size, read once.
#[derive(Clone,Copy)]
struct Within { o: V,z: V,inner: f64,r: f64,span: [f64;2],lean: [f64;2] }

impl Within {
    fn holds(&self,p: V) -> bool {
        let (h,rho) = (dot(sub(p,self.o),self.z),off_axis(p,self.o,self.z));
        rho <= self.r && rho >= self.inner && h >= self.span[0]+self.lean[0]*rho && h <= self.span[1]+self.lean[1]*rho
    }
    fn level(&self,joint: Joint,p: V) -> f64 {
        let (h,rho) = (dot(sub(p,self.o),self.z),off_axis(p,self.o,self.z));
        let g = OUT[0]*(self.span[1]-self.span[0]);
        match joint {
            Joint::Top => h-(self.span[1]+self.lean[1]*rho)-g,
            Joint::Bottom => (self.span[0]+self.lean[0]*rho)-h-g,
            Joint::Outer => rho-self.r*(1.+OUT[1]),
            Joint::Hole => self.inner*(1.-OUT[1])-rho,
        }
    }
}

/// One piece at one station, as it runs across: a face's ends' turns (each None where the piece
/// ends the run there and its contact is lost before the corner), or a fan's turn at its start and
/// how far it turns.
#[derive(Clone,Copy,Debug)]
enum Span { Face([Option<f64>;2]),Fan(f64,f64) }

/// **A run of pieces charted by stations** (`Chart`): rows from `band[0]` to `band[1]`, its turn at
/// `boundary` (the corner between its first two pieces, or its one piece's end) kept by whole turns
/// nearest its reading on `table` (read along the stations, each step on from the last), so every
/// row reads one copy; its ending pieces cut at their joints (`joints`, the first's and the last's).
struct Stations<'a> { rows: Rows<'a>,run: Vec<Piece>,band: [f64;2],table: Vec<f64>,within: Within,joints: [Option<Joint>;2] }

/// One station's readings: each piece's span, the part of it charted (`ranges`, from its start in
/// the run's order), and the sheet's points at the two ends of that.
struct Row { sigma: f64,spans: Vec<Span>,ranges: Vec<[f64;2]>,rails: Vec<[V;2]> }

impl Stations<'_> {
    fn sigma(&self,s: f64) -> f64 { self.band[0]+s*(self.band[1]-self.band[0]) }
    /// The run's anchor: the end its turn is tabled at — its first piece's end where that is a face
    /// or an open fan, else its start.
    fn anchor(&self) -> End {
        let m = self.rows.m();
        match self.run[0] {
            face @ Piece::Face {..} => face.face_ends(m)[1],
            Piece::Fan {from:Some(end),..} | Piece::Fan {from:None,to:Some(end),..} => end,
            Piece::Fan {..} => unreachable!("a fan with an end"),
        }
    }
    /// The reference turn of the run's anchor at the fraction `s` along the stations.
    fn near(&self,s: f64) -> f64 {
        let n = self.table.len()-1;
        let x = (s*n as f64).clamp(0.,n as f64);
        let i = (x.floor() as usize).min(n-1);
        self.table[i]+(x-i as f64)*(self.table[i+1]-self.table[i])
    }
    /// **Each piece's span at `sigma`**, the anchor nearest `near`: the pieces either side of it
    /// read on from the turn they share with their neighbour; refused where an inner fan's first
    /// root ahead is not the run's (its shape changed) or its faces' rates agree within it.
    fn spans(&self,sigma: f64,near: f64) -> Result<Vec<Span>,Unbuilt> {
        let r = &self.rows;
        let m = r.m();
        let n = self.run.len();
        let mut out: Vec<Option<Span>> = vec![None;n];
        // (the anchor is the first piece's end, or the start of the second)
        let a = nearest(r.end_root(self.anchor(),sigma)?,near);
        // forward from the anchor: the turn each piece starts at
        let first_fan_open_start = matches!(self.run[0],Piece::Fan {from:None,..});
        let mut phi = a;
        let start = if matches!(self.run[0],Piece::Face {..}) || first_fan_open_start { 1 } else { 0 };
        for i in start..n {
            let from = phi;
            let span = match self.run[i] {
                face @ Piece::Face {k,..} => {
                    let [_,end] = face.face_ends(m);
                    let to = r.end_root(end,sigma).map(|x| nearest(x,from));
                    let _ = k;
                    match to {
                        Ok(to) => { phi = to; Span::Face([Some(from),Some(to)]) }
                        Err(why) if i == n-1 => { let _ = why; Span::Face([Some(from),None]) }
                        Err(why) => return Err(why),
                    }
                }
                Piece::Fan {from:start_end,to,way,..} => {
                    let start_end = start_end.expect("a fan after the anchor starts at a root");
                    let Some((w,hit)) = r.fan_from(start_end,sigma)? else { return Err(changed(sigma,"a fan at a concave corner")) };
                    if w != way { return Err(changed(sigma,&format!("a fan turned the other way, piece {i} of {n}"))) }
                    match (to,hit) {
                        (Some(to),Some((h,gap))) if h == to => { phi = from+way as f64*gap; Span::Fan(from,way as f64*gap) }
                        (Some(_),_) => return Err(changed(sigma,"a fan's first root ahead is another's")),
                        (None,Some((_,gap))) => Span::Fan(from,way as f64*gap),
                        (None,None) => Span::Fan(from,way as f64*TAU),
                    }
                }
            };
            out[i] = Some(span);
        }
        // back from the anchor: the first piece, where it is not the anchor's start
        if start == 1 {
            match self.run[0] {
                face @ Piece::Face {..} => {
                    let [begin,_] = face.face_ends(m);
                    let from = r.end_root(begin,sigma).ok().map(|x| nearest(x,a));
                    out[0] = Some(Span::Face([from,Some(a)]));
                }
                Piece::Fan {to,way,..} => {
                    let to = to.expect("a fan with an end");
                    let Some((w,hit)) = r.fan_to(to,sigma)? else { return Err(changed(sigma,"a fan at a concave corner")) };
                    if w != way { return Err(changed(sigma,&format!("a fan turned the other way, piece 0 of {n}"))) }
                    let gap = hit.map_or(TAU,|h| h.1);
                    out[0] = Some(Span::Fan(a-way as f64*gap,way as f64*gap));
                }
            }
        }
        // (each inner fan's faces' rates of opposite signs across it)
        for (i,span) in out.iter().enumerate() {
            if let (Piece::Fan {c,..},Some(Span::Fan(s,d))) = (self.run[i],span) {
                let mid = s+0.5*d;
                let (b,f) = (r.end_wave(c,Side::Before,sigma)?,r.end_wave(c,Side::After,sigma)?);
                if !(b.at(mid)*f.at(mid) < 0.) { return Err(changed(sigma,"a fan whose faces' rates agree")) }
            }
        }
        Ok(out.into_iter().map(|x| x.expect("every piece's span")).collect())
    }
    /// **Piece `e`'s sheet at `u` across its span** at `sigma`, in the run's order.
    fn at(&self,e: usize,span: Span,u: f64,sigma: f64) -> Result<V,Unbuilt> {
        let r = &self.rows;
        match (self.run[e],span) {
            (Piece::Face {k,branch,rev},Span::Face(ends)) => {
                let w = if rev { 1.-u } else { u };
                let near = match ends { [Some(a),Some(b)] => a+u*(b-a),[Some(a),None] => a,[None,Some(b)] => b,[None,None] => unreachable!("a face's end") };
                let phi = nearest(r.root(k,w,branch,sigma)?,near);
                r.carried(r.thread.at(k,w,phi).0,sigma)
            }
            (Piece::Fan {c,..},Span::Fan(s,d)) => r.carried(r.thread.at(c,0.,s+u*d).0,sigma),
            _ => unreachable!("a span of its piece"),
        }
    }
    /// **Where the run's outer end on its first piece (`start`) or its last is cut** at `sigma` by
    /// `joint`: read inward from that end, the fraction of the piece from it at which it first stands
    /// within the grown boundary — all of it before that past the boundary, outside the reach,
    /// wherever its rail in the run stands. A face's contact lost short of the end (its branch
    /// folding back before the corner) is no sheet there: read on from the first point it has,
    /// which must stand past the boundary. Where all it has stands past the boundary, and where the
    /// crossing comes nearer its rail than that, a sliver of `KEEP` of it beside the rail is kept (past
    /// the boundary too, so outside the reach): the cut runs on continuously as the piece leaves the
    /// reach whole. None where its first point stands within the boundary.
    fn cut(&self,start: bool,span: Span,joint: Joint,sigma: f64) -> Result<Option<f64>,Unbuilt> {
        let e = if start { 0 } else { self.run.len()-1 };
        let u = |x: f64| if start { x } else { 1.-x };
        let past = |x: f64| -> Result<bool,Unbuilt> { Ok(self.within.level(joint,self.at(e,span,u(x),sigma)?) > 0.) };
        let mut last_past = None;
        let mut within = None;
        for i in 0..=RANGED {
            let x = i as f64/RANGED as f64;
            match past(x) {
                Err(_) if last_past.is_none() => continue,
                Err(why) => return Err(why),
                Ok(true) => last_past = Some(x),
                Ok(false) => { within = Some(x); break }
            }
        }
        let Some(a) = last_past else { return Ok(None) };
        // (the whole of what it has past the boundary: a sliver beside its rail kept, past it too)
        let Some(b) = within else { return Ok(past(1.-KEEP).ok().filter(|&p| p).map(|_| 1.-KEEP)) };
        let mut failed = None;
        let (a,b) = crate::util::roots::bisect(a,b,|a,b| 0.5*(a+b),|a,b| { let m = 0.5*(a+b); m != a && m != b },
            |m| match past(m) { Ok(p) => p,Err(why) => { failed.get_or_insert(why); false } });
        if let Some(why) = failed { return Err(why) }
        Ok(Some((0.5*(a+b)).min(1.-KEEP)))
    }
    /// **The joint of the run's outer end** on its first piece (`start`) or its last: the boundary
    /// of the grown reach that at every one of `READ` stations the end stands past and the piece
    /// comes back within (`cut`), the one keeping least of the piece; None where none does but the
    /// end itself stands outside the reach at every station, the piece charted whole (a root at a
    /// corner, a fan short of a turn).
    fn joint(&self,start: bool) -> Result<Option<Joint>,Unbuilt> {
        let n = READ[0];
        let rows: Vec<Result<(f64,Vec<Span>),Unbuilt>> = crate::util::par::indices(n+1,|j| {
            let sigma = self.sigma(j as f64/n as f64);
            Ok((sigma,self.spans(sigma,self.near(j as f64/n as f64))?))
        });
        let rows = rows.into_iter().collect::<Result<Vec<_>,_>>()?;
        let e = if start { 0 } else { self.run.len()-1 };
        let mut best: Option<(Joint,f64)> = None;
        'joint: for joint in [Joint::Top,Joint::Bottom,Joint::Outer,Joint::Hole] {
            let mut kept = 0f64;
            for (sigma,spans) in &rows {
                match self.cut(start,spans[e],joint,*sigma) {
                    Ok(Some(x)) => kept = kept.max(1.-x),
                    other => {
                        if crate::debug() {
                            let end = self.at(e,spans[e],if start { 0. } else { 1. },*sigma).map(|p| self.within.level(joint,p));
                            eprintln!("generated: {joint:?} cuts the run's {} end nowhere at station {sigma:.4} ({other:?}; its end's level {end:?})",if start { "first" } else { "last" })
                        }
                        continue 'joint
                    }
                }
            }
            if best.is_none_or(|b| kept < b.1) { best = Some((joint,kept)) }
        }
        if let Some((joint,_)) = best { return Ok(Some(joint)) }
        for (sigma,spans) in &rows {
            let whole = match spans[e] { Span::Face(ends) => ends.iter().all(Option::is_some),Span::Fan(_,d) => d.abs() < TAU };
            let ok = whole && self.at(e,spans[e],if start { 0. } else { 1. },*sigma).is_ok_and(|p| !self.within.holds(p));
            if !ok { return Err(unfitted(&format!("a run's ending piece {:?} leaves the reach through no one boundary of it",self.run[e]))) }
        }
        Ok(None)
    }
}

impl Chart for Stations<'_> {
    type Row = Row;
    fn row(&self,s: f64) -> Result<Row,Unbuilt> {
        let sigma = self.sigma(s);
        let spans = self.spans(sigma,self.near(s))?;
        let n = self.run.len();
        let mut ranges = vec![[0.,1.];n];
        let lost = || unfitted(&format!("a run's ending piece at station {sigma:.6} leaves its joint's side of the reach"));
        if let Some(joint) = self.joints[0] { ranges[0][0] = self.cut(true,spans[0],joint,sigma)?.ok_or_else(lost)?; }
        if let Some(joint) = self.joints[1] { ranges[n-1][1] = 1.-self.cut(false,spans[n-1],joint,sigma)?.ok_or_else(lost)?; }
        if !(ranges.iter().all(|r| r[0] < r[1])) { return Err(lost()) }
        // the rails: each corner the run passes read once, for both pieces beside it
        let mut rails = Vec::with_capacity(n);
        for e in 0..n {
            let [lo,hi] = ranges[e];
            rails.push([self.at(e,spans[e],lo,sigma)?,self.at(e,spans[e],hi,sigma)?]);
        }
        for e in 1..n { rails[e][0] = rails[e-1][1]; }
        Ok(Row {sigma,spans,ranges,rails})
    }
    fn point(&self,row: &Row,e: usize,w: f64) -> Result<V,Unbuilt> {
        if w == 0. { return Ok(row.rails[e][0]) }
        if w == 1. { return Ok(row.rails[e][1]) }
        let [lo,hi] = row.ranges[e];
        self.at(e,row.spans[e],lo+w*(hi-lo),row.sigma)
    }
}

/// How many stations the run's reach and shape are read at, how many points across each piece, and
/// how many stations its anchor's turn is tabled at.
const READ: [usize;2] = [32,16];
const TABLE: usize = 256;
/// How many stations past those a run reaches at its band runs, and on how many points across each
/// piece its rows there are read clear of the reach.
const MARGIN: usize = 1;
const CLEAR: usize = 128;

/// How finely a copy's sheets are read for the turns they take about the observer's axis.
const SPREAD: [usize;2] = [256,32];

/// **The candidates within `reach` charted by stations** (see the module), asked where the chart
/// over the screw's turn refuses (`turned`, its refusal): that refusal stands where the reach is no
/// ring about the observer's axis, the thread's axis is not square to it, or `n · V` at a station
/// is no wave of the turn.
pub(super) fn candidates(thread: &Thread,rack: &Rack,reach: &Reach,tol: f64,turned: Unbuilt) -> Result<Option<Generated>,Unbuilt> {
    let Reach::Turned {o,z,inner,r,span:_,lean} = *reach else { return Err(turned) };
    let span = reach.heights().expect("a cylinder's heights");
    let Reach::Turned {span:ends,..} = *reach else { unreachable!("a ring") };
    if dot(thread.axis,z).abs() > 1e-12 { return Err(turned) }
    let rows = Rows {thread,rack};
    let m = rows.m();
    let within = Within {o,z,inner,r,span:ends,lean};
    let inside = |p: V| within.holds(p);
    // **the stations**: each stretch of the thread's band within the reach that lies within its
    // length, a little past it either way (no round number), so each sheet ends outside the reach
    let Some(stretches) = thread.stretches(o,z,inner,r,span) else { return Ok(None) };
    let bands: Vec<[f64;2]> = stretches.into_iter().filter(|&[a,b]| a >= thread.ends[0] && b <= thread.ends[1]).map(|[a,b]| {
        let g = SLAB*(b-a);
        [(a-g).max(thread.ends[0]),(b+g).min(thread.ends[1])]
    }).collect();
    // (the premise: a wave at every generator, read at the middle of each band)
    for band in &bands {
        let sigma = 0.5*(band[0]+band[1]);
        if (0..m).any(|k| [0.,0.5,1.].iter().any(|&w| rows.wave(k,w,sigma).is_none())) { return Err(turned) }
    }
    let mut chains: Vec<Brep> = Vec::new();
    let mut turns: Vec<f64> = Vec::new();
    let mut step = 0_f64;
    let x_axis = { let q = sub(thread.centre,o); let q = sub(q,scale(z,dot(q,z))); if norm(q) > 0. { unit(q) } else { return Err(turned) } };
    let y_axis = cross(z,x_axis);
    for band in bands {
        let at = |j: usize| band[0]+(band[1]-band[0])*j as f64/READ[0] as f64;
        // **the stations at which a face's branch, or a fan from a root, reaches**
        let face_js = |k: usize,b: Branch| -> Vec<usize> { (0..=READ[0]).filter(|&j| { let sigma = at(j); (0..=READ[1]).any(|i| {
            let w = i as f64/READ[1] as f64;
            rows.root(k,w,b,sigma).ok().and_then(|phi| rows.carried(thread.at(k,w,phi).0,sigma).ok()).is_some_and(inside)
        }) }).collect() };
        let fan_js = |start: End| -> Vec<usize> { (0..=READ[0]).filter(|&j| { let sigma = at(j);
            let Ok(Some((way,hit))) = rows.fan_from(start,sigma) else { return false };
            let Ok(e) = rows.end_root(start,sigma) else { return false };
            let d = way as f64*hit.map_or(TAU,|h| h.1);
            (0..=READ[1]).any(|i| rows.carried(thread.at(start.corner,0.,e+d*i as f64/READ[1] as f64).0,sigma).is_ok_and(inside))
        }).collect() };
        let fan_reaches = |start: End| !fan_js(start).is_empty();
        let faces: Vec<((usize,Branch),Vec<usize>)> = (0..m).flat_map(|k| [(k,1),(k,-1)]).map(|(k,b)| ((k,b),face_js(k,b))).filter(|x| !x.1.is_empty()).collect();
        if crate::debug() { eprintln!("generated: by stations over {band:?}, the faces' branches reaching: {:?}",faces.iter().map(|x| x.0).collect::<Vec<_>>()) }
        let reaching = |piece: Piece| match piece { Piece::Face {k,branch,..} => faces.iter().any(|x| x.0 == (k,branch)),Piece::Fan {..} => false };
        // (each face's branch a run has taken, and each root at a corner a fan of a run starts or
        // ends at)
        let mut taken: Vec<(usize,Branch)> = Vec::new();
        let mut fanned: Vec<End> = Vec::new();
        let same_face = |run: &[Piece],x: Piece| run.iter().any(|p| matches!((p,x),(Piece::Face {k:a,branch:b,..},Piece::Face {k:c,branch:d,..}) if (*a,*b) == (c,d)));
        // the seeds: every face's branch that reaches, then every fan that reaches from a root no
        // run's fan holds (a run of the crest's corners alone)
        let corners_ends: Vec<End> = (0..m).filter(|&c| rows.convex(c)).flat_map(|c| [Side::Before,Side::After].into_iter()
            .flat_map(move |side| [1,-1].map(|branch| End {corner:c,side,branch}))).collect();
        // (each read at the middle of the stations it reaches at)
        let middle = |_js: &[usize]| 0.5*(band[0]+band[1]);
        let mut seeds: Vec<(Piece,f64)> = faces.iter().map(|((k,b),js)| (Piece::Face {k:*k,branch:*b,rev:false},middle(js))).collect();
        seeds.extend(corners_ends.iter().filter_map(|&e| {
            let js = fan_js(e);
            if js.is_empty() { return None }
            match rows.fan_from(e,middle(&js)) {
                Ok(Some((way,_))) => Some((Piece::Fan {c:e.corner,from:Some(e),to:None,way},middle(&js))),
                _ => None,
            }
        }));
        for (seed,mid) in seeds {
            match seed {
                Piece::Face {k,branch,..} if taken.contains(&(k,branch)) => continue,
                Piece::Fan {from:Some(e),..} if fanned.contains(&e) => continue,
                _ => {}
            }
            // **the run about it**, piece by piece either way while a fan, or the face past it,
            // reaches at some station
            let mut run = vec![seed];
            loop {
                let last = *run.last().expect("a piece");
                if let Piece::Fan {c,from:Some(from),to:None,way} = last {
                    // (a seed fan: on to the face past it where that reaches)
                    let next = rows.fan_from(from,mid)?.and_then(|(_,hit)| hit).map(|(end,_)| (end,Piece::face_from(end,m)));
                    let Some((end,next)) = next.filter(|x| reaching(x.1)) else { break };
                    *run.last_mut().expect("a piece") = Piece::Fan {c,from:Some(from),to:Some(end),way};
                    if same_face(&run,next) { return Err(unfitted("the thread's whole section reaches the blank at a station")) }
                    run.push(next);
                    continue
                }
                let Piece::Face {..} = last else { break };
                let exit = last.face_ends(m)[1];
                let Some((way,hit)) = rows.fan_from(exit,mid)? else { break };
                let next = hit.map(|(end,_)| Piece::face_from(end,m));
                let goes_on = next.is_some_and(reaching);
                if !goes_on && !fan_reaches(exit) { break }
                if next.is_some_and(|x| same_face(&run,x)) { return Err(unfitted("the thread's whole section reaches the blank at a station")) }
                if !goes_on { run.push(Piece::Fan {c:exit.corner,from:Some(exit),to:None,way}); break }
                let (end,_) = hit.expect("a root ahead");
                run.push(Piece::Fan {c:exit.corner,from:Some(exit),to:Some(end),way});
                run.push(next.expect("the face past it"));
                if run.len() > 4*m { return Err(unfitted("a run round the section that never ends")) }
            }
            loop {
                let first = run[0];
                if let Piece::Fan {from:Some(from),..} = first {
                    // (a seed fan: back to the face before it where that reaches)
                    let prev = Piece::face_to(from,m);
                    if !reaching(prev) { break }
                    if same_face(&run,prev) { return Err(unfitted("the thread's whole section reaches the blank at a station")) }
                    run.insert(0,prev);
                    continue
                }
                let Piece::Face {..} = first else { break };
                let entry = first.face_ends(m)[0];
                let Some((way,hit)) = rows.fan_to(entry,mid)? else { break };
                let prev = hit.map(|(end,_)| Piece::face_to(end,m));
                let goes_on = prev.is_some_and(reaching);
                if !goes_on && !fan_reaches(entry) { break }
                if prev.is_some_and(|x| same_face(&run,x)) { return Err(unfitted("the thread's whole section reaches the blank at a station")) }
                if !goes_on { run.insert(0,Piece::Fan {c:entry.corner,from:None,to:Some(entry),way}); break }
                let (end,_) = hit.expect("a root behind");
                run.insert(0,Piece::Fan {c:entry.corner,from:Some(end),to:Some(entry),way});
                run.insert(0,prev.expect("the face before it"));
                if run.len() > 4*m { return Err(unfitted("a run round the section that never ends")) }
            }
            for piece in &run {
                match *piece {
                    Piece::Face {k,branch,..} => taken.push((k,branch)),
                    Piece::Fan {from,to,..} => {
                        fanned.extend(from.into_iter().chain(to));
                        // (an open fan's root ahead at the middle station, where it has one)
                        if let (Some(e),None) = (from,to) { if let Ok(Some((_,Some((h,_))))) = rows.fan_from(e,mid) { fanned.push(h) } }
                        if let (None,Some(e)) = (from,to) { if let Ok(Some((_,Some((h,_))))) = rows.fan_to(e,mid) { fanned.push(h) } }
                    }
                }
            }
            if crate::debug() { eprintln!("generated: the run {run:?} grown at station {mid:.4}") }
            // **its own stations**: those at which a piece of it reaches, and a step past them either
            // way (its shape need hold only there: past them, where no piece of it reaches, the
            // contact may fold or turn back as it will)
            let js: Vec<usize> = run.iter().flat_map(|piece| match *piece {
                Piece::Face {k,branch,..} => faces.iter().find(|x| x.0 == (k,branch)).map_or(Vec::new(),|x| x.1.clone()),
                Piece::Fan {from:Some(e),..} => fan_js(e),
                Piece::Fan {from:None,to:Some(e),..} => fan_js(e),
                Piece::Fan {..} => Vec::new(),
            }).collect();
            let (j0,j1) = (js.iter().min().copied().unwrap_or(0),js.iter().max().copied().unwrap_or(READ[0]));
            let mut ends = [j0.saturating_sub(MARGIN),(j1+MARGIN).min(READ[0])];
            let own = loop {
                let own = [at(ends[0]),at(ends[1])];
                let chart = Stations {rows:Rows {thread,rack},run:run.clone(),band:own,table:vec![0.;2],within,joints:[None;2]};
                // (its rows at its ends clear of the reach, a point its contact has not there clear
                // too, else a step further)
                let clear = |s: f64| -> bool {
                    let sigma = chart.sigma(s);
                    let Ok(a) = chart.rows.end_root(chart.anchor(),sigma) else { return false };
                    let Ok(spans) = chart.spans(sigma,a) else { return false };
                    (0..run.len()).all(|e| (0..=CLEAR).all(|i| chart.at(e,spans[e],i as f64/CLEAR as f64,sigma).map_or(true,|p| !inside(p))))
                };
                let at_ends = [ends[0] == 0 || clear(0.),ends[1] == READ[0] || clear(1.)];
                if at_ends == [true,true] { break own }
                if !at_ends[0] { ends[0] -= 1 }
                if !at_ends[1] { ends[1] += 1 }
            };
            // **its anchor's turn tabled along the stations**, and its shape held at each
            let band = own;
            let at = |j: usize| band[0]+(band[1]-band[0])*j as f64/READ[0] as f64;
            let mut chart = Stations {rows:Rows {thread,rack},run:run.clone(),band,table:vec![0.;2],within,joints:[None;2]};
            let mut table = Vec::with_capacity(TABLE+1);
            for j in 0..=TABLE {
                let sigma = band[0]+(band[1]-band[0])*j as f64/TABLE as f64;
                let s = chart.rows.end_root(chart.anchor(),sigma)?;
                let s = match table.last() { Some(&last) => nearest(s,last),None => s };
                if let Some(&last) = table.last() { if (s-last).abs() > 0.25*PI { return Err(changed(sigma,"its anchor turns too far between two stations")) } }
                table.push(s);
            }
            chart.table = table;
            for j in 0..=READ[0] { chart.spans(at(j),chart.near(j as f64/READ[0] as f64))?; }
            // (its ending pieces cut where they leave the reach)
            chart.joints = [chart.joint(true)?,chart.joint(false)?];
            if crate::debug() { eprintln!("generated: the run {run:?} charted by the thread's stations over {band:?}, cut at {:?}",chart.joints) }
            let clock = crate::util::clock::Instant::now();
            let nets = fitted(&run,&chart,0.25*tol)?;
            if crate::timing() { eprintln!("stations: the run's sheets fitted in {:?}",clock.elapsed()) }
            let named = nets.into_iter().zip(&run).map(|(net,piece)| (net,match piece {
                Piece::Face {k,..} => format!("generated face {k}"),Piece::Fan {c,..} => format!("generated fan {c}") })).collect();
            chains.push(crate::build::sheets(named).map_err(|e| Unbuilt::Failed(e.saying(|e| format!("the thread's generated sheets: {e}"))))?);
            // (the turns about the observer's axis its sheets take within the reach, and the most
            // any two neighbours on the grid they are read on turn apart where one is within: no
            // point between them stands farther than that past them)
            let read: Vec<Result<Vec<(f64,bool)>,Unbuilt>> = crate::util::par::indices(SPREAD[0]+1,|i| {
                let row = chart.row(i as f64/SPREAD[0] as f64)?;
                let mut out = Vec::with_capacity(run.len()*(SPREAD[1]+1));
                for e in 0..run.len() {
                    for j in 0..=SPREAD[1] {
                        let p = chart.point(&row,e,j as f64/SPREAD[1] as f64)?;
                        let q = sub(p,o);
                        out.push((dot(q,y_axis).atan2(dot(q,x_axis)),inside(p)));
                    }
                }
                Ok(out)
            });
            let read = read.into_iter().collect::<Result<Vec<_>,_>>()?;
            let apart = |a: (f64,bool),b: (f64,bool)| if a.1 || b.1 { (b.0-a.0+PI).rem_euclid(TAU)-PI } else { 0. };
            for (i,row) in read.iter().enumerate() {
                for (k,&a) in row.iter().enumerate() {
                    if a.1 { turns.push(a.0) }
                    if k%(SPREAD[1]+1) != SPREAD[1] { step = step.max(apart(a,row[k+1]).abs()) }
                    if i+1 < read.len() { step = step.max(apart(a,read[i+1][k]).abs()) }
                }
            }
        }
    }
    if chains.is_empty() { return Ok(None) }
    let pitch = TAU/rack.copies as f64;
    if rack.copies < 2 { return Ok(Some(Generated {candidates:chains,sector:None,given:Vec::new()})) }
    if let Some(sector) = reach.sector_holding(x_axis,&turns,pitch) {
        if crate::debug() { eprintln!("generated: one copy within {sector:?}") }
        return Ok(Some(Generated {candidates:chains,sector:Some((sector,rack.copies)),given:Vec::new()}))
    }
    // **else one sector and the copies that reach into it**: where one copy's sheets within the
    // reach span more than a pitch (the helicon's tooth spaces run across the ring, curved, and meet
    // where its teeth come to a point), the sector a pitch wide centred on one copy is trimmed with
    // every copy whose turns come within it — their union there is the sweep's there — cut from the
    // blank's sector and patterned round (`closed::sector_cut`)
    let first = turns.first().copied().unwrap_or(0.);
    let (lo,hi) = turns.iter().map(|&a| (a-first+PI).rem_euclid(TAU)-PI).fold((f64::INFINITY,f64::NEG_INFINITY),|(l,h),a| (l.min(a),h.max(a)));
    if !(lo <= hi) { return Ok(None) }
    let from = first+0.5*(lo+hi)-0.5*pitch;
    // (copy `c` stands `c` pitches round: it reaches into the sector where half its span and half
    // the sector's, and the most its turns' neighbours stand apart, reach that far)
    let reach_copies = (((hi-lo)/2.+step)/pitch+0.5).ceil() as i64-1;
    if crate::debug() { eprintln!("generated: a copy's turns read to within {:.4} of a pitch",step/pitch) }
    if 2*reach_copies+1 >= rack.copies as i64 {
        if crate::debug() { eprintln!("generated: a copy spans {:.3} pitches: every copy trimmed at once",(hi-lo)/pitch) }
        let mut out = Vec::new();
        for c in 0..rack.copies { let g = rack.copy(c)?; out.extend(chains.iter().map(|b| b.moved(&g))) }
        return Ok(Some(Generated {candidates:out,sector:None,given:Vec::new()}))
    }
    let mut out = Vec::new();
    for c in -reach_copies..=reach_copies {
        let g = rack.copy(c.rem_euclid(rack.copies as i64) as usize)?;
        out.extend(chains.iter().map(|b| b.moved(&g)));
    }
    let Reach::Turned {span,..} = *reach else { unreachable!("a ring") };
    let sector = Reach::Sector {o,z,x:x_axis,inner,r,span,lean,from,pitch};
    if crate::debug() { eprintln!("generated: a copy spans {:.3} pitches: {sector:?} trimmed with {} copies",(hi-lo)/pitch,2*reach_copies+1) }
    Ok(Some(Generated {candidates:out,sector:Some((sector,rack.copies)),given:Vec::new()}))
}

/// How far past the band of stations its sheets run, as a part of it: no round number.
const SLAB: f64 = 0.00317;
