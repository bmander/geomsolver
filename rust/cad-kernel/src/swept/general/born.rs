//! **The crossing of an edge's fan and the wall of a face of it, built from the corner it is born
//! at** (#1039).
//!
//! The fan's point `X(t, s) = M(s) e(t)` stands on the wall where the face's plane, posed at another
//! instant `s + δ`, holds it and moves square to it: with `d(X, ·)` its signed distance from the
//! face's plane over the roll, `d = d′ = 0` at `s + δ`. The edge lies in the face, so `d(X, s) = 0`
//! for every `t`, and
//!
//! ```text
//! d(X, s + δ) = F′ δ + F″ δ²/2 + F‴ δ³/6 + …
//! ```
//!
//! with `F′, F″, F‴` its rates at `s`. `δ = 0` with `F′ = 0` is the path the two walls touch along,
//! the edge's rail. **With that root divided out** the crossing is
//!
//! ```text
//! G₁ = d/δ = F′ + F″ δ/2 + F‴ δ²/6 + … = 0
//! G₂ = (d′ − G₁)/δ = F″/2 + F‴ δ/3 + … = 0
//! ```
//!
//! so `δ = −3F″/(2F‴)` and `F′ = 3F″²/(8F‴)` to first order. It comes to the rail only where
//! `F′ = F″ = 0`: where the face's fold passes the edge, the corner it is born at. There it is one
//! smooth branch, tangent to the rail — `r` from the corner it stands of the order of `r²` off it —
//! and `G` is regular in `(t, s, δ)`, its rates `∇F′`, `∇F″/2` and `F‴/3`, where the two walls'
//! own equation `A(u, s) = B(u′, s′)` is singular all along the rail. **The faces keep one half of
//! it**: at the instant the wall holds the point `F″` is `−½` what it is at `s`, to first order, so
//! it changes sign at the corner, and a wall bounds only where it is positive (`Tool::fold`).
//!
//! The branch is marched so outward from its corner, read on the motion and the tool and not on the
//! sheets fitted to them.
use crate::util::fmath::Det;
use super::{Moving,Tool,V,rate,rate2};
use crate::geom::{Curve,Rigid};
use crate::family::Sheet;
use crate::swept::closed::Unbuilt;
use crate::tolerant::Tol;
use crate::trajectory::{Trajectory,Twist};
use crate::util::space::{add,cross,distance,dot,norm,scale,sub};

/// Edge `edge`'s fan and face `face`'s wall, over their boxes of parameters (`[u, s]` each).
pub(super) struct Pair<'a> {
    pub(super) read: &'a Tool<'a>,
    pub(super) path: &'a Trajectory,
    pub(super) edge: usize,
    pub(super) face: usize,
    pub(super) fan: &'a Sheet,
    pub(super) wall: &'a Sheet,
    pub(super) fan_box: [[f64;2];2],
    pub(super) wall_box: [[f64;2];2],
    /// How near two instants are one (`closed::grain`).
    pub(super) grain: f64,
    pub(super) size: f64,
    pub(super) tol: f64,
}

/// A point of the divided system: `(t, s, δ)`.
type Y = [f64;3];

/// What the system reads at a `Y`: the point in space, `G`, its rates, and the point's own rates by
/// `t` and `s`.
struct At { p: V,g: [f64;2],j: [Y;2],along: [V;2] }

/// The corner a branch is born at: its `t` and `s`, the way the faces keep the branch there, and its
/// place.
struct Corner { t: f64,s: f64,way: Y,p: V }

/// A branch marched from its corner: its points, and how far each unknown moves a point (`settle`).
pub(super) struct Branch { chain: Vec<(Y,V)>,counted: Y }

impl Branch {
    /// Whether it starts or ends at `q`.
    pub(super) fn ends_at(&self,q: V,within: f64) -> bool {
        [self.chain[0].1,self.chain[self.chain.len()-1].1].iter().any(|&p| distance(p,q) <= within)
    }
}

/// The first step of a march, of the tool's size, and the shortest one halved to.
const FIRST: f64 = 1e-3;
const SHORTEST: f64 = 1e-7;
/// The longest step, of the tool's size.
const LONGEST: f64 = 1./64.;
/// Of what its terms are made of, what is no rounding's in a corner's rates.
const RESOLVED: f64 = 1e-9;
/// The parts the wall's roll is cut into where a corner is asked whether the face's plane holds it all
/// along, and the share of the lengths read that is rounding's there.
const HELD: usize = 16;
const HOLDS: f64 = 1e-12;
/// The most points a march takes.
const MOST: usize = 20_000;

impl Pair<'_> {
    fn posed(&self,s: f64) -> Result<Rigid,Unbuilt> { let q = self.path.pose(s)?; Ok(Rigid {r:q.r,t:q.p}) }

    fn moving(&self,s: f64) -> Result<Moving,Unbuilt> {
        Ok(Moving {w:Twist::body(self.path.at(s)?),dw:rate(self.path,s)?,at:None,side:0.})
    }

    fn ends(&self) -> (V,V) { let ([p0,p1],_) = self.read.edges[self.edge].unwrap(); (p0,sub(p1,p0)) }

    fn at(&self,[t,s,d]: Y) -> Result<At,Unbuilt> {
        let (n,_,o) = &self.read.faces[self.face];
        let (n,o) = (*n,*o);
        let (p0,e) = self.ends();
        let x = add(p0,scale(e,t));
        let (m,back) = (self.posed(s)?,self.posed(s+d)?.inverse());
        let (w,m1) = (Twist::body(self.path.at(s)?),self.moving(s+d)?);
        let p = m.point(x);
        let y = back.point(p);
        // the point's rates by `t` and `s`, in space and carried back to the tool posed at `s + δ`
        let along = [m.vector(e),m.vector(w.velocity(x))];
        let [yt,ys] = along.map(|v| back.vector(v));
        let (a,b,c) = (dot(n,sub(y,o)),-dot(n,m1.w.velocity(y)),self.read.fold(&m1,self.face,y));
        let turn = |v: V| -dot(n,cross(m1.w.omega,v));
        let g1 = a/d;
        let g2 = (b-g1)/d;
        let (at,az) = (dot(n,yt),dot(n,ys)+b);
        let (bt,bz) = (turn(yt),turn(ys)+c);
        Ok(At {p,g:[g1,g2],along,j:[[at/d,az/d,g2],[(bt-at/d)/d,(bz-az/d)/d,(c-2.*g2)/d]]})
    }

    /// **The sine of the walls' angle at `p`, read off the motion**: the wall's normal is the face's own,
    /// posed at the instant the wall comes to `p`, and the fan's square to the edge and the way the edge's
    /// point goes. (The sheets' own rates run parallel at a wall's fold: beside the hypoid's toe corner
    /// their normal there was rounding's, the sine read 1 for 3e-3, and seeds along the fold rail were
    /// traced as crossings of their own.)
    pub(super) fn sine(&self,p: V) -> Result<f64,Unbuilt> {
        let (uv,xy) = (self.fan.inverse(p),self.wall.inverse(p));
        let (p0,e) = self.ends();
        let m = self.posed(uv[1])?;
        let v = Twist::body(self.path.at(uv[1])?).velocity(add(p0,scale(e,uv[0])));
        let fan = m.vector(cross(e,v));
        let wall = self.posed(xy[1])?.vector(self.read.faces[self.face].0);
        let long = norm(fan);
        // (a point the edge does not carry off its own line: no angle to be told, the reach its most)
        Ok(if long > RESOLVED*norm(e)*norm(v) { norm(cross(scale(fan,1./long),wall)) } else { 0. })
    }

    /// `F″` where the wall holds the branch's point.
    fn bounds(&self,[t,s,d]: Y) -> Result<f64,Unbuilt> {
        let (p0,e) = self.ends();
        let p = self.posed(s)?.point(add(p0,scale(e,t)));
        Ok(self.read.fold(&self.moving(s+d)?,self.face,self.posed(s+d)?.inverse().point(p)))
    }

    /// **The corner `F′ = F″ = 0` beside `(t, s)`**, by Newton along the edge and the roll: none where
    /// no fold passes the edge there (the root lies elsewhere, or nowhere), refused where one does
    /// and the branch it bears is not told by its first rates.
    fn corner(&self,t0: f64,s0: f64,near: f64) -> Result<Option<Corner>,Unbuilt> {
        let n = self.read.faces[self.face].0;
        let (p0,e) = self.ends();
        let read = |t: f64,s: f64| -> Result<([f64;2],[[f64;2];2],f64,[f64;3]),Unbuilt> {
            let (m,ddw) = (self.moving(s)?,rate2(self.path,s)?);
            let x = add(p0,scale(e,t));
            let v = m.w.velocity(x);
            // `F′ = −n · v(x)`, `F″` (`Tool::fold`), and their rates along the edge and by the roll
            let f1 = -dot(n,v);
            let f2 = self.read.fold(&m,self.face,x);
            let slope = |y: V| -dot(n,cross(m.dw.omega,y))+dot(n,cross(m.w.omega,cross(m.w.omega,y)));
            let held = -dot(n,ddw.velocity(x))+dot(n,add(cross(m.dw.omega,v),cross(m.w.omega,m.dw.velocity(x))));
            let j = [[-dot(n,cross(m.w.omega,e)),-dot(n,m.dw.velocity(x))],[slope(e),held]];
            // `F‴`, of a point standing still in space: it moves by `−v` in the tool
            let f3 = held-slope(v);
            let (w,dw,l) = (norm(m.w.omega),norm(m.dw.omega),norm(e));
            let speed = norm(v);
            Ok(([f1,f2],j,f3,[w*l+w*speed+norm(m.dw.v0),dw*l+w*w*l,norm(ddw.v0)+norm(ddw.omega)*norm(x)+w*w*speed+dw*speed+w*norm(m.dw.v0)+1e-300]))
        };
        let (mut t,mut s) = (t0,s0);
        let (mut settled,mut last) = (false,f64::INFINITY);
        for _ in 0..40 {
            let (f,j,..) = read(t,s)?;
            let det = j[0][0]*j[1][1]-j[0][1]*j[1][0];
            if !(det.abs() > 0.) { break }
            let (dt,ds) = ((f[0]*j[1][1]-f[1]*j[0][1])/det,(f[1]*j[0][0]-f[0]*j[1][0])/det);
            (t,s) = (t-dt,s-ds);
            if !t.is_finite() || !s.is_finite() || (s-s0).abs() > 1. { break }
            // (settled to rounding, or where within the roll's grain a step no longer halves the last)
            let step = dt.abs()+ds.abs();
            if step <= 1e-13*(1.+t.abs()+s.abs()) || (step <= self.grain && step > 0.5*last) { settled = true; break }
            last = step;
        }
        let place = |t: f64,s: f64| -> Result<V,Unbuilt> { Ok(self.posed(s)?.point(add(p0,scale(e,t)))) };
        let q = place(t0,s0)?;
        if !settled || (s-s0).abs() > 4.*self.grain+near || distance(place(t,s)?,q) > 4.*self.tol+near*self.size {
            // (a fold passing the edge where it runs along the path, or stands still on it)
            // (the instant is known to its grain: `F″` there nought to what it changes over that)
            let (f,j,_,scales) = read(t0,s0)?;
            if f[1].abs() <= RESOLVED*scales[2]+4.*self.grain*(j[1][0].abs()+j[1][1].abs()) {
                return Err(Unbuilt::failed(format!("face {}'s fold comes to edge {} at {s0} at no corner of its own: the crossing of its wall and the edge's fan born there is not told",self.face,self.edge)))
            }
            return Ok(None)
        }
        // **a corner the face's plane holds over the whole roll** (a point of the axis the plane turns
        // about) solves the system, `d = d′ = 0`, for every `δ`: `(t, s, δ)` is its one solution beside
        // the corner at each, `∇F′` and `∇F″` being apart there, and the branch it bears is that one
        // point. Read at the wall's instants, `d` and `d′` both.
        let here = place(t,s)?;
        let (o,l) = (self.read.faces[self.face].2,self.size+norm(here));
        let mut holds = true;
        for k in 0..=HELD {
            let r = self.wall_box[1][0]+(self.wall_box[1][1]-self.wall_box[1][0])*k as f64/HELD as f64;
            let (y,w) = (self.posed(r)?.inverse().point(here),Twist::body(self.path.at(r)?));
            holds = holds && dot(n,sub(y,o)).abs() <= HOLDS*l && dot(n,w.velocity(y)).abs() <= HOLDS*(norm(w.omega)*l+norm(w.v0));
        }
        if holds { return Ok(None) }
        let (_,j,f3,scales) = read(t,s)?;
        let [f1t,f1s] = j[0];
        let across = f1t.dhypot(f1s);
        // the way along the path, `F′` held at nought, on which `F″` falls
        let (mut dt,mut ds) = (-f1s/across,f1t/across);
        let mut df2 = j[1][0]*dt+j[1][1]*ds;
        if !(f3.abs() > RESOLVED*scales[2] && across > RESOLVED*scales[0] && df2.abs() > RESOLVED*(j[1][0].abs()+j[1][1].abs()).max(scales[1])) {
            return Err(Unbuilt::failed(format!("the crossing of face {}'s wall and edge {}'s fan born where its fold passes the edge, at {s}, is not told by its rates there: F‴ {f3:e}, |∇F′| {across:e}, F″ along the path {df2:e}",self.face,self.edge)))
        }
        if df2 > 0. { (dt,ds,df2) = (-dt,-ds,-df2) }
        Ok(Some(Corner {t,s,way:[dt,ds,-1.5*df2/f3],p:place(t,s)?}))
    }

    /// How far within both walls' parameters `y` stands, their instants held to `[fan, wall]`,
    /// negative past an edge of either: each parameter's room, along the wall's line of the tolerance's.
    fn room(&self,y: Y,p: V,[fan,wall]: [[f64;2];2]) -> f64 {
        let s1 = y[1]+y[2];
        let line = |s: f64| [self.wall.d1([0.,s]).0,self.wall.d1([1.,s]).0];
        let within = |v: f64,[lo,hi]: [f64;2],slack: f64| (v-lo+slack).min(hi-v+slack);
        // (an instant of the contact's change is found to its grain, its corner to its rounding)
        let instant = (4.*self.grain).max(1e-12);
        let mut room = within(y[0],self.fan_box[0],1e-12).min(within(y[1],fan,instant)).min(within(s1,wall,instant));
        if room >= 0. {
            let [a,b] = line(s1);
            let way = sub(b,a);
            let long = dot(way,way).max(1e-300);
            room = room.min(within(dot(sub(p,a),way)/long,self.wall_box[0],4.*self.tol/long.sqrt()));
        }
        room
    }

    /// `y` brought onto the branch by minimum-norm Newton, its unknowns counted as they move the
    /// point: the point there and the unit way along the branch.
    fn settle(&self,mut y: Y,counted: Y) -> Option<(Y,V,Y,V)> {
        let mut last = f64::INFINITY;
        for _ in 0..40 {
            if y[2] == 0. { return None }
            let at = self.at(y).ok()?;
            let j: [Y;2] = at.j.map(|r| std::array::from_fn(|k| r[k]/counted[k]));
            let (a,b,c) = (dot(j[0],j[0]),dot(j[0],j[1]),dot(j[1],j[1]));
            let det = a*c-b*b;
            if !(det > 0.) { return None }
            let (l0,l1) = ((at.g[0]*c-at.g[1]*b)/det,(at.g[1]*a-at.g[0]*b)/det);
            let step: Y = std::array::from_fn(|k| (j[0][k]*l0+j[1][k]*l1)/counted[k]);
            let size = (0..3).map(|k| (step[k]*counted[k]).dpowi(2)).sum::<f64>().sqrt();
            if !size.is_finite() { return None }
            // (settled to a millionth of the tolerance, or where a step no longer halves the last:
            // beside the corner the branch is read to the rounding of `d` over `δ²`, along itself)
            if size <= 1e-6*self.tol || (size > 0.5*last && size <= 1e-3*(y[2]*counted[2]).abs()) {
                let way = cross(j[0],j[1]);
                let way: Y = std::array::from_fn(|k| way[k]/counted[k]);
                let v = add(scale(at.along[0],way[0]),scale(at.along[1],way[1]));
                let speed = norm(v);
                if !(speed > 0.) { return None }
                return Some((y,at.p,way.map(|x| x/speed),scale(v,1./speed)))
            }
            y = std::array::from_fn(|k| y[k]-step[k]);
            last = size;
        }
        None
    }

    /// **The branch born at the corner `q` of the two walls**, at `(t, s)` of the edge and the roll,
    /// marched to where it leaves either wall's parameters or comes back to the path at another of
    /// its corners: none where no fold passes the edge there, or where the half the faces keep
    /// leaves the walls at once. Refused by name where the corner's rates do not tell the branch, or
    /// the march loses it.
    pub(super) fn born(&self,q: V,t: f64,s: f64) -> Result<Option<Branch>,Unbuilt> {
        let Some(c) = self.corner(t,s,0.)? else { return Ok(None) };
        let lost = |p: V,why: &str| Unbuilt::failed(format!("the crossing of face {}'s wall and edge {}'s fan, born at {q:?}, is lost at {p:?}: {why}",self.face,self.edge));
        let (p0,e) = self.ends();
        let m = self.posed(c.s)?;
        let velocity = m.vector(self.moving(c.s)?.w.velocity(add(p0,scale(e,c.t))));
        let counted: Y = { let w = norm(velocity).max(RESOLVED*self.size); [norm(e),w,w] };
        let first = add(scale(m.vector(e),c.way[0]),scale(velocity,c.way[1]));
        let speed = norm(first);
        if !(speed > 0.) { return Err(lost(q,"the path stands still at its corner")) }
        let mut way = c.way.map(|x| x/speed);
        let mut heading = scale(first,1./speed);
        let side = way[2].signum();
        let mut y: Y = [c.t,c.s,0.];
        let mut p = c.p;
        let mut chain: Vec<(Y,V)> = vec![(y,q)];
        let mut h = FIRST*self.size;
        let whole = [self.fan_box[1],self.wall_box[1]];
        while chain.len() < MOST {
            let on = |h: f64| self.settle(std::array::from_fn(|k| y[k]+h*way[k]),counted)
                .filter(|(_,at,..)| { let moved = distance(*at,p); moved <= 1.5*h && moved >= 0.5*h })
                .map(|(z,at,w,v)| if dot(v,heading) < 0. { (z,at,w.map(|x| -x),scale(v,-1.)) } else { (z,at,w,v) });
            let next = on(h).filter(|n| dot(n.3,heading) >= crate::ssi::STEP_TURN);
            // (come back to the path: at another corner of it, landed there)
            let back = chain.len() > 1 && (y[2]+h*way[2])*side <= 0.;
            if back {
                let f = -y[2]/way[2];
                let end = self.corner(y[0]+f*way[0],y[1]+f*way[1],2.*h/speed.max(1e-300))?;
                let Some(end) = end.filter(|c| distance(c.p,p) <= 4.*h) else { if h > SHORTEST*self.size { h *= 0.5; continue } return Err(lost(p,"it comes back to the path at no corner of it")) };
                chain.push(([end.t,end.s,0.],end.p));
                break
            }
            let Some((z,at,w,v)) = next else {
                h *= 0.5;
                if h < SHORTEST*self.size { return Err(lost(p,"no step settles on it")) }
                continue
            };
            if self.room(z,at,whole) < 0. {
                if let Some(end) = self.leaves(y,z,counted,whole) { if distance(end.1,p) > self.tol { chain.push(end) } }
                break
            }
            chain.push((z,at));
            (y,p,way) = (z,at,w);
            if dot(v,heading) > crate::ssi::STEP_STRAIGHT { h = (1.5*h).min(LONGEST*self.size) }
            heading = v;
        }
        if chain.len() < 2 { return Ok(None) }
        if chain.len() >= MOST { return Err(lost(p,"it runs on past every step a march may take")) }
        if crate::debug() {
            let last = chain[chain.len()-1];
            eprintln!("general: face {}'s wall and edge {}'s fan cross from their corner {q:?}, {:.2e} from its own root, through {} points to {:?}, F″ {:.3e} there",
                self.face,self.edge,distance(c.p,q),chain.len(),last.1,self.bounds(last.0).unwrap_or(f64::NAN));
        }
        Ok(Some(Branch {chain,counted}))
    }

    /// The last of the branch from `inside` to `outside` that stands within both walls' parameters.
    fn leaves(&self,mut inside: Y,mut outside: Y,counted: Y,spans: [[f64;2];2]) -> Option<(Y,V)> {
        let mut end = None;
        for _ in 0..60 {
            let mid: Y = std::array::from_fn(|k| 0.5*(inside[k]+outside[k]));
            match self.on(mid,counted) {
                Some((z,at)) if self.room(z,at,spans) >= 0. => {
                    // (nearer than a settling's stop: there is no point between to be told)
                    let near = end.is_some_and(|e: (Y,V)| distance(e.1,at) <= 1e-3*self.tol);
                    (inside,end) = (z,Some((z,at)));
                    if near { break }
                }
                Some((z,_)) => outside = z,
                None => outside = mid,
            }
        }
        end
    }

    /// **The branch's stretches over the instants `spans`** of the fan and of the wall — a run of each
    /// (`crossed`), or the whole — as curves.
    pub(super) fn over(&self,branch: &Branch,spans: [[f64;2];2]) -> Result<Vec<Curve>,Unbuilt> {
        let Branch {chain,counted} = branch;
        let mut runs: Vec<Vec<(Y,V)>> = Vec::new();
        let mut before: Option<(Y,V,bool)> = None;
        for &(y,p) in chain {
            let held = self.room(y,p,spans) >= 0.;
            match (before,held) {
                (Some((z,_,true)),false) => if let Some(end) = self.leaves(z,y,*counted,spans) {
                    let run = runs.last_mut().unwrap();
                    if distance(end.1,run[run.len()-1].1) > self.tol { run.push(end) }
                },
                (Some((_,_,true)),true) => runs.last_mut().unwrap().push((y,p)),
                (Some((z,_,false)),true) => {
                    let start = self.leaves(y,z,*counted,spans).filter(|e| distance(e.1,p) > self.tol);
                    runs.push(start.into_iter().chain([(y,p)]).collect())
                }
                (None,true) => runs.push(vec![(y,p)]),
                (_,false) => {}
            }
            before = Some((y,p,held));
        }
        runs.into_iter().filter(|r| r.len() > 1).map(|run| {
            let from = run[0].1;
            crate::meeting::laid_through(run,&|x| self.on(x,*counted),Tol::new(self.tol)).ok_or_else(||
                Unbuilt::failed(format!("the crossing of face {}'s wall and edge {}'s fan from {from:?} is followed by no curve",self.face,self.edge)))
        }).collect()
    }

    /// The branch's point beside `y`.
    fn on(&self,y: Y,counted: Y) -> Option<(Y,V)> { self.settle(y,counted).map(|(z,at,..)| (z,at)) }
}
