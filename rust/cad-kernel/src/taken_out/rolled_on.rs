//! **A round kept as a net, rolled on** (#993, `rolled_on`): a round's sheet carried on past its end
//! by its own ball, rolled on between the two faces it rounds.
//!
//! A file keeps most rounds as nets, which end where the round did. Run on straight, one leaves the
//! faces it is tangent to as they turn, or as it was itself turning, and the edge between them, which
//! lies where they touch, is lost within a step. The round has more to say than its last tangents: its
//! last row of poles is a section of a ball, which touches a face at each end, and the ball rolls on
//! between those two. What the file gave is left as it is: the sections rolled are poles added after
//! its last.
use super::super::geom::{Surface,V};
use super::super::nurbs::{fit_refined,interpolate,Net};
use super::Foot;
use crate::util::fmath::Det;
use crate::util::space::{add,cross,distance,dot,norm,scale,sub,unit};

/// How far off a ball's section, in its radii, a net's last row may stand and be one: a file's cubics
/// follow an arc to a thousandth of its radius.
const SECTION: f64 = 0.01;
/// The sine of the most a file's round leans off a face it is tangent to.
const TANGENT: f64 = 0.02;
/// How many radii a net's last row takes to come onto the ball it is a little off.
const EASED: f64 = 2.;
/// The most stretches the sections are fitted over.
const MOST: usize = 1024;
/// The sine of the most a ball's way to its foot leans off the wall's normal there.
const FOOT: f64 = 1e-6;

/// A ball touching two faces: its centre and the ways from it to where it touches them.
#[derive(Clone,Copy,Debug)]
struct Ball { c: V,e: [V;2] }

/// The round's ball at the end of its net, and the faces it rolls between.
pub(super) struct Rolling<'a> {
    walls: [&'a Surface;2],
    /// The radius, and the side of each wall's normal the centre stands on.
    r: f64,
    side: [f64;2],
    first: Ball,
    /// The way it goes on.
    way: V,
    /// The angle each fraction across stands at, of the whole turn, and how far off, in radii.
    row: Row,
}

/// The last row of a net, its poles and weights and its knots across.
struct Row { poles: Vec<V>,weights: Option<Vec<f64>>,degree: usize,knots: Vec<f64> }

/// `net` with its `u` and `v` changed about.
fn turned(net: &Net) -> Net {
    fn t<T: Copy>(r: &[Vec<T>]) -> Vec<Vec<T>> { (0..r[0].len()).map(|j| r.iter().map(|r| r[j]).collect()).collect() }
    Net::of(net.dv,net.du,net.vknots.clone(),net.uknots.clone(),t(&net.poles),net.weights.as_ref().map(|w| t(w)))
}

/// `net` with its `u` run the other way.
fn backward(net: &Net) -> Net {
    let [a,z] = net.domain()[0];
    let mut knots: Vec<f64> = net.uknots.iter().map(|k| a+z-k).collect();
    knots.reverse();
    let mut poles = net.poles.clone();
    poles.reverse();
    let weights = net.weights.clone().map(|mut w| { w.reverse(); w });
    Net::of(net.du,net.dv,knots,net.vknots.clone(),poles,weights)
}

/// `net` looked at so that its end `k`, `high` is the end of its `u`.
fn facing(net: &Net,k: usize,high: bool) -> Net {
    let n = if k == 0 { net.clone() } else { turned(net) };
    if high { n } else { backward(&n) }
}

/// The two ends of the row of `net` at its end `k`, `high`, and its normal at each: where the ball
/// touches the faces it rounds, if that row is a section of one.
pub(super) fn ends(net: &Net,k: usize,high: bool) -> Option<[(V,V);2]> {
    let n = facing(net,k,high);
    let [[_,z],[a,b]] = n.domain();
    let at = |v: f64| { let (p,x,y) = n.d1(z,v); let m = cross(x,y); (norm(m) > 1e-12*norm(x)*norm(y) && norm(m) > 0.).then(|| (p,unit(m))) };
    Some([at(a)?,at(b)?])
}

/// Whether `wall` touches a round at `p`, `n` its normal there and `r` a length of it: how far off.
pub(super) fn touches(wall: &Surface,(p,n): (V,V),r: f64) -> Option<f64> {
    let (_,m,h) = Foot {s:wall,uv:None}.of(p,1e-3*r)?;
    (h.abs() <= SECTION*r && norm(cross(m,n)) <= TANGENT).then_some(h.abs())
}

impl<'a> Rolling<'a> {
    /// The ball whose section the row of `net` at its end `k`, `high` is, touching `walls` at the row's
    /// ends in turn; none where it is a section of none.
    pub(super) fn of(net: &Net,k: usize,high: bool,walls: [&'a Surface;2],tol: f64) -> Option<Rolling<'a>> {
        let n = facing(net,k,high);
        let [[y,z],[a,b]] = n.domain();
        // (the row's poles its last only where the net is clamped there)
        if n.du != 3 || n.uknots[n.uknots.len()-4..].iter().any(|&t| t != z) || n.vknots[..=n.dv].iter().any(|&t| t != a)
            || n.vknots[n.vknots.len()-n.dv-1..].iter().any(|&t| t != b) || !(z > y) { return None }
        let [p,q] = [n.point(z,a),n.point(z,b)];
        let wide = distance(p,q);
        let feet = [(p,walls[0]),(q,walls[1])].map(|(p,w)| Foot {s:w,uv:None}.of(p,wide));
        let [(p1,m0,_),(q1,m1,_)] = [feet[0]?,feet[1]?];
        // the centre is as far from each foot, on whichever sides of them the two normals meet
        let (r,side) = [[1.,1.],[1.,-1.],[-1.,1.],[-1.,-1.]].into_iter().filter_map(|s: [f64;2]| {
            let (d,g) = (sub(q1,p1),sub(scale(m0,s[0]),scale(m1,s[1])));
            let r = dot(d,g)/dot(g,g);
            let c = [add(p1,scale(m0,s[0]*r)),add(q1,scale(m1,s[1]*r))];
            (r > 0. && distance(c[0],c[1]) <= SECTION*r).then_some((r,s,distance(c[0],c[1])/r))
        }).filter(|&(r,s,_)| {
            // the row itself round that centre, on the near side of it
            let c = add(p1,scale(m0,s[0]*r));
            (0..=16).all(|i| (distance(n.point(z,a+(b-a)*i as f64/16.),c)-r).abs() <= SECTION*r)
        }).min_by(|x,y| x.2.total_cmp(&y.2)).map(|x| (x.0,x.1))?;
        let mid = n.point(z,0.5*(a+b));
        let c = scale(add(add(p1,scale(m0,side[0]*r)),add(q1,scale(m1,side[1]*r))),0.5);
        let e = [unit(sub(p1,c)),unit(sub(q1,c))];
        // less than half a turn, and the row the shorter way round
        let half = add(e[0],e[1]);
        if norm(half) < 0.1 || norm(cross(e[0],e[1])) < TANGENT || dot(sub(mid,c),half) <= 0. { return None }
        let out = n.d1(z,0.5*(a+b)).1;
        let axis = unit(cross(e[0],e[1]));
        if dot(unit(out),axis).abs() < 0.5 { return None }
        let way = if dot(out,axis) < 0. { scale(axis,-1.) } else { axis };
        let row = Row {poles:n.poles.last()?.clone(),weights:n.weights.as_ref().map(|w| w[w.len()-1].clone()),degree:n.dv,knots:n.vknots.clone()};
        let mut ball = Rolling {walls,r,side,first:Ball {c,e},way,row};
        // (the ball itself, touching both, which the file's row is a little off)
        ball.first = ball.at(&mut walls.map(|s| Foot {s,uv:None}),c,way,tol)?;
        Some(ball)
    }

    /// The ball in the plane through `c` square to `way`, near there, touching both walls.
    fn at(&self,feet: &mut [Foot;2],c: V,way: V,tol: f64) -> Option<Ball> {
        let mut x = c;
        for _ in 0..30 {
            let (p,n,h) = feet[0].of(x,tol)?;
            let (q,m,k) = feet[1].of(x,tol)?;
            let d = super::solve3([n,m,way],[self.side[0]*self.r-h,self.side[1]*self.r-k,dot(way,sub(c,x))]);
            if !d.iter().all(|v| v.is_finite()) || norm(d) > self.r { return None }
            x = add(x,d);
            if norm(d) <= 1e-3*tol {
                let e = [unit(sub(p,x)),unit(sub(q,x))];
                // (a foot held at a wall's edge is where the wall ends, not where the ball touches it)
                return (norm(cross(e[0],n)).max(norm(cross(e[1],m))) <= FOOT).then_some(Ball {c:x,e})
            }
        }
        None
    }

    /// The centres of the ball rolled `by`, or as far as it goes: each with how far it has come.
    fn rolled(&self,by: f64,tol: f64) -> Vec<(f64,V)> {
        let mut feet = self.walls.map(|s| Foot {s,uv:None});
        let mut out = vec![(0.,self.first.c)];
        let (mut way,mut h) = (self.way,(0.2*self.r).min(by/8.));
        let least = 1e-3*h;
        while out.last().unwrap().0 < by*(1.-1e-9) && out.len() < 4000 {
            let (s,c) = *out.last().unwrap();
            let h1 = h.min(by-s);
            let mut tried = feet.clone();
            let next = self.at(&mut tried,add(c,scale(way,h1)),way,tol).and_then(|b| {
                let t = cross(b.e[0],b.e[1]);
                // (its two contacts drawing together or opposite: the round ends)
                if norm(t) < TANGENT || norm(add(b.e[0],b.e[1])) < 0.1 { return None }
                let t = unit(t);
                let t = if dot(t,way) < 0. { scale(t,-1.) } else { t };
                (dot(t,way) > 0.995 && distance(b.c,c) < 1.5*h1).then_some((b,t))
            });
            match next {
                Some((b,t)) => { out.push((s+distance(b.c,c),b.c)); way = t; feet = tried; h = (1.4*h).min(by/8.).min(2.*self.r); }
                None => { h = 0.5*h1; if h < least { break } }
            }
        }
        out
    }

    /// The poles of the ball's section across, each with its weight, as the net's last row has them.
    fn section(&self,b: &Ball) -> Option<Vec<(V,f64)>> {
        let turn = |e: &[V;2]| norm(cross(e[0],e[1])).datan2(dot(e[0],e[1]));
        let n = self.row.poles.len();
        // one arc of a conic: its middle pole where its end tangents meet, weighted to be the circle's
        if let (2,3,Some(w)) = (self.row.degree,n,&self.row.weights) {
            let k = 1.+dot(b.e[0],b.e[1]);
            let end = |i: usize| add(b.c,scale(b.e[i],self.r));
            return Some(vec![(end(0),w[0]),(super::super::fillet::across(b.c,b.e,self.r),(0.5*k*w[0]*w[2]).sqrt()),(end(1),w[2])])
        }
        // else the row's own points, each at its share of the turn and as far out as it stood
        let was = &self.first;
        let (full,now) = (turn(&was.e),turn(&b.e));
        let ways = |b: &Ball| { let x = b.e[0]; (x,unit(sub(b.e[1],scale(x,dot(x,b.e[1]))))) };
        let ((x0,y0),(x,y)) = (ways(was),ways(b));
        let axis = unit(cross(x,y));
        let axis0 = unit(cross(x0,y0));
        let ones = vec![1.;n];
        let w = self.row.weights.as_ref().unwrap_or(&ones);
        let one = |poles: Vec<V>| super::super::nurbs::BSpline::of(self.row.degree,self.row.knots.clone(),poles,None,false);
        let top = one(self.row.poles.iter().zip(w).map(|(p,w)| scale(sub(*p,was.c),*w)).collect());
        let low = one(w.iter().map(|w| [*w,0.,0.]).collect());
        let c = super::super::nurbs::interpolate_on(&|v| {
            let h = low.point(v)[0];
            let d = scale(top.point(v),1./h);
            let a = dot(d,y0).datan2(dot(d,x0))*now/full;
            let out = (dot(d,d)-dot(d,axis0)*dot(d,axis0)).max(0.).sqrt();
            scale(add(scale(add(scale(x,a.dcos()),scale(y,a.dsin())),out),scale(axis,dot(d,axis0))),h)
        },self.row.degree,self.row.knots.clone())?;
        Some(c.poles.iter().zip(w).map(|(p,w)| (add(b.c,scale(*p,1./w)),*w)).collect())
    }

    /// `net` (the one this was read of, at its end `k`, `high`) with the ball's sections after its last
    /// row, `by` further or as far as the ball goes, and how far that is; none where it goes nowhere.
    pub(super) fn on(&self,net: &Net,k: usize,high: bool,by: f64,tol: f64) -> Option<(Net,f64)> {
        let path = self.rolled(by,tol);
        let (far,_) = *path.last()?;
        if path.len() < 5 || far < 0.1*self.r { return None }
        let (ts,cs): (Vec<f64>,Vec<V>) = path.iter().map(|&(s,c)| (s/far,c)).unzip();
        let guide = interpolate(&cs,&ts,3)?;
        let read = |u: f64| -> Option<Vec<(V,f64)>> {
            let (c,d) = guide.d1(u);
            let mut feet = self.walls.map(|s| Foot {s,uv:None});
            self.section(&self.at(&mut feet,c,if u == 0. { self.way } else { unit(d) },tol)?)
        };
        // the file's row where it stands, a little off the ball's own, eased onto it
        let start = self.section(&self.first)?;
        let ones = vec![1.;start.len()];
        let w0 = self.row.weights.as_ref().unwrap_or(&ones);
        let off: Vec<(V,f64)> = start.iter().zip(self.row.poles.iter().zip(w0)).map(|(s,(p,w))| (sub(*p,s.0),w-s.1)).collect();
        if off.iter().any(|o| norm(o.0) > 2.*SECTION*self.r) { return None }
        // (homogeneous about the first centre, that a weight's error moves no far point)
        let about = self.first.c;
        let rows = |u: f64| -> Option<Vec<(V,f64)>> {
            let ease = (1.-u*far/(EASED*self.r)).max(0.).powi(3);
            let s = if u == 0. { start.clone() } else { read(u)? };
            Some(s.iter().zip(&off).map(|(s,o)| { let w = s.1+o.1*ease; (scale(sub(add(s.0,scale(o.0,ease)),about),w),w) }).collect())
        };
        let ((knots,fitted),_,miss) = fit_refined(4,MOST,tol,|ts: &[f64]| {
            let at: Vec<Vec<(V,f64)>> = ts.iter().map(|&u| rows(u)).collect::<Option<_>>()?;
            let fits: Vec<[super::super::nurbs::BSpline;2]> = (0..start.len()).map(|j| Some([
                interpolate(&at.iter().map(|r| r[j].0).collect::<Vec<_>>(),ts,3)?,
                interpolate(&at.iter().map(|r| [r[j].1,0.,0.]).collect::<Vec<_>>(),ts,3)?])).collect::<Option<_>>()?;
            let misses = ts.windows(2).map(|w| super::super::nurbs::BESIDE.iter().chain(&[0.5]).map(|f| {
                let u = w[0]+(w[1]-w[0])*f;
                rows(u).map_or(f64::INFINITY,|r| r.iter().zip(&fits).map(|(r,f)| distance(r.0,f[0].point(u)).max(self.r*(r.1-f[1].point(u)[0]).abs())).fold(0.,f64::max))
            }).fold(0.,f64::max)).collect();
            Some(((fits[0][0].knots.clone(),fits),misses))
        })?;
        if !(miss <= 10.*tol) { return None }
        let seen = facing(net,k,high);
        let (z,[a,b]) = (seen.domain()[0][1],seen.domain()[1]);
        let rate = norm(seen.d1(z,0.5*(a+b)).1);
        if !(rate > 0.) { return None }
        let count = fitted[0][0].poles.len();
        let weight = |i: usize,j: usize| fitted[j][1].poles[i][0];
        if (0..count).any(|i| (0..fitted.len()).any(|j| !(weight(i,j) > 0.))) { return None }
        let mut poles: Vec<Vec<V>> = (0..count).map(|i| (0..fitted.len()).map(|j| add(about,scale(fitted[j][0].poles[i],1./weight(i,j)))).collect()).collect();
        let mut weights: Vec<Vec<f64>> = (0..count).map(|i| (0..fitted.len()).map(|j| weight(i,j)).collect()).collect();
        poles[0] = self.row.poles.clone();
        weights[0] = w0.clone();
        let next = Net::of(3,seen.dv,knots.iter().map(|t| t*far/rate).collect(),seen.vknots.clone(),poles,seen.weights.is_some().then_some(weights));
        let joined = seen.joined_u(&next,tol)?;
        // (faced back as it was given)
        let back = if high { joined } else { backward(&joined) };
        Some((if k == 0 { back } else { turned(&back) },far))
    }
}

/// **`net` carried on round its sections**, past both its ends across them (`k` the way across), by a
/// quarter turn at most each: where every section across is one arc of a conic, as a round's is of its
/// ball's circle, the same conic run on. None where they are not.
pub(super) fn round_on(net: &Net,k: usize) -> Option<Net> {
    let n = facing(net,k,true);
    let ([a,z],Some(w)) = (n.domain()[0],&n.weights) else { return None };
    if n.du != 2 || n.poles.len() != 3 || n.uknots[..3].iter().any(|&t| t != a) || n.uknots[3..].iter().any(|&t| t != z) { return None }
    let h = |i: usize,j: usize| -> [f64;4] { let (p,w) = (n.poles[i][j],w[i][j]); [p[0]*w,p[1]*w,p[2]*w,w] };
    let count = n.poles[0].len();
    // the row of poles where the conics' blossom is read at `s` and `t`
    let row = |s: f64,t: f64| -> Option<(Vec<V>,Vec<f64>)> {
        (0..count).map(|j| {
            let (a,b,c) = (h(0,j),h(1,j),h(2,j));
            let q: [f64;4] = std::array::from_fn(|i| (1.-s)*(1.-t)*a[i]+(s*(1.-t)+t*(1.-s))*b[i]+s*t*c[i]);
            (q[3] > 1e-3*w[1][j]).then(|| ([q[0]/q[3],q[1]/q[3],q[2]/q[3]],q[3]))
        }).collect::<Option<Vec<_>>>().map(|r| r.into_iter().unzip())
    };
    let [v0,v1] = n.domain()[1];
    let end = |t: f64| -> Option<Vec<Vec<V>>> {
        // (from the end `t` is past, or before)
        let from = if t > 1. { 1. } else { 0. };
        let part = Net::of(2,n.dv,vec![0.,0.,0.,1.,1.,1.],n.vknots.clone(),vec![row(from,from)?.0,row(from,t)?.0,row(t,t)?.0],
            Some(vec![row(from,from)?.1,row(from,t)?.1,row(t,t)?.1]));
        (0..=8).map(|i| { let v = v0+(v1-v0)*i as f64/8.; [0.,0.5,1.].iter().map(|&u| { let (_,x,_) = part.d1(u,v); (norm(x) > 0.).then(|| unit(x)) }).collect() }).collect()
    };
    let within = |t: f64| end(t).is_some_and(|r| r.iter().all(|d| dot(d[0],d[1]) > 0.7 && dot(d[1],d[2]) > 0.7 && dot(d[0],d[2]) > 0.));
    let far = |sense: f64| -> Option<f64> {
        let at = |x: f64| 0.5+sense*(0.5+x);
        let (mut lo,mut hi) = (0.,0.01);
        if !within(at(hi)) { return None }
        while within(at(hi)) { lo = hi; hi *= 2.; if hi > 100. { return Some(at(lo)) } }
        for _ in 0..30 { let m = 0.5*(lo+hi); if within(at(m)) { lo = m } else { hi = m } }
        Some(at(lo))
    };
    let (s,t) = (far(-1.)?,far(1.)?);
    let rows = [row(s,s)?,row(s,0.)?,row(0.,0.)?,row(0.,1.)?,row(1.,1.)?,row(1.,t)?,row(t,t)?];
    let at = |x: f64| if x == 0. { a } else if x == 1. { z } else { a+(z-a)*x };
    let knots = [s,s,s,0.,0.,1.,1.,t,t,t].map(at).to_vec();
    let (mut poles,mut weights): (Vec<Vec<V>>,Vec<Vec<f64>>) = rows.into_iter().unzip();
    // (what the file gave, as it gave it)
    for i in 0..3 { poles[i+2] = n.poles[i].clone(); weights[i+2] = w[i].clone(); }
    let out = Net::of(2,n.dv,knots,n.vknots.clone(),poles,Some(weights));
    Some(if k == 0 { out } else { turned(&out) })
}

/// How far round its circle a section is carried on, at most.
const QUARTER: f64 = std::f64::consts::FRAC_PI_2;

/// **`net` run on past its end `k`, `high`, each section across that end along its own circle**: the
/// one the whole section lies on where every section is an arc, a round's across or a tube's; else the
/// one it bends along at the end. By `by` where they are straight, by less the more they bend, a
/// quarter turn at most. None where the net is not clamped there, or an end of it is a point.
pub(super) fn bent_on(net: &Net,k: usize,high: bool,by: f64,tol: f64) -> Option<Net> {
    let n = facing(net,k,high);
    let ([y,z],du) = (n.domain()[0],n.du);
    if du < 2 || n.uknots[n.uknots.len()-du-1..].iter().any(|&t| t != z) { return None }
    let stations: Vec<f64> = (0..n.poles[0].len()).map(|j| super::super::nurbs::greville(&n.vknots,n.dv,j)).collect();
    // a section's end, its way on there, the way it bends and how sharply
    struct End { p: V,t: V,m: V,bend: f64,rate: f64,arc: bool }
    let ends: Vec<End> = stations.iter().map(|&v| {
        let (p,d,_) = n.d1(z,v);
        let rate = norm(d);
        if !(rate > 1e-9*norm(sub(n.point(y,v),p))/(z-y) && rate > 0.) { return None }
        let t = scale(d,1./rate);
        // by the whole section where that is an arc, its circle tangent to it at the end
        let far = n.point(y,v);
        let w = sub(far,p);
        let across = sub(w,scale(t,dot(w,t)));
        let m = if norm(across) > 1e-9*norm(w) { unit(across) } else { [0.;3] };
        let bend = 2.*dot(w,m)/dot(w,w);
        let arc = (0..=8).all(|i| {
            let q = sub(n.point(y+(z-y)*i as f64/8.,v),p);
            let (a,b) = (dot(q,t),dot(q,m));
            let r = 1./bend.max(1e-300);
            let off = if bend*norm(w) < 1e-9 { norm(sub(q,scale(t,a))) } else { ((a*a+(b-r)*(b-r)).sqrt()-r).abs().max(norm(sub(sub(q,scale(t,a)),scale(m,b)))) };
            off <= 1e-3*norm(w)
        });
        Some(End {p,t,m,bend,rate,arc})
    }).collect::<Option<_>>()?;
    let ends = if ends.iter().all(|e| e.arc) { ends } else {
        let h = 1e-3*(z-y);
        ends.into_iter().zip(&stations).map(|(e,&v)| {
            let (b,a) = (n.d1(z,v).1,n.d1(z-h,v).1);
            let c = scale(sub(b,a),1./(h*e.rate*e.rate));
            let c = sub(c,scale(e.t,dot(c,e.t)));
            let bend = norm(c);
            End {m:if bend > 0. { scale(c,1./bend) } else { [0.;3] },bend,..e}
        }).collect()
    };
    let point = |e: &End,s: f64| -> V {
        let l = by/(1.+(e.bend*by/QUARTER).powi(2)).sqrt()*s;
        let a = e.bend*l;
        let (x,h) = if a < 1e-6 { (l,0.5*a*l) } else { (a.dsin()/e.bend,(1.-a.dcos())/e.bend) };
        add(e.p,add(scale(e.t,x),scale(e.m,h)))
    };
    // (each station's own points, then through the stations on the net's own basis along the end)
    let ones = vec![1.;stations.len()];
    let last = n.poles.len()-1;
    let w = n.weights.as_ref().map_or(&ones,|w| &w[last]);
    let low = super::super::nurbs::BSpline::of(n.dv,n.vknots.clone(),w.iter().map(|w| [*w,0.,0.]).collect(),None,false);
    let row = |s: f64| -> Option<Vec<V>> {
        let at: Vec<V> = ends.iter().zip(&stations).map(|(e,&v)| scale(point(e,s),low.point(v)[0])).collect();
        let c = super::super::nurbs::interpolate_on(&|v| at[stations.iter().position(|&t| t == v).expect("a station")],n.dv,n.vknots.clone())?;
        Some(c.poles.iter().zip(w).map(|(p,w)| scale(*p,1./w)).collect())
    };
    let (fits,_,miss) = fit_refined(4,MOST,tol,|ts: &[f64]| {
        let rows: Vec<Vec<V>> = ts.iter().map(|&s| row(s)).collect::<Option<_>>()?;
        let fits: Vec<super::super::nurbs::BSpline> = (0..stations.len()).map(|j| interpolate(&rows.iter().map(|r| r[j]).collect::<Vec<_>>(),ts,du)).collect::<Option<_>>()?;
        let misses = ts.windows(2).map(|x| super::super::nurbs::BESIDE.iter().chain(&[0.5]).map(|f| {
            let s = x[0]+(x[1]-x[0])*f;
            row(s).map_or(f64::INFINITY,|r| r.iter().zip(&fits).map(|(p,c)| distance(*p,c.point(s))).fold(0.,f64::max))
        }).fold(0.,f64::max)).collect();
        Some((fits,misses))
    })?;
    if !(miss <= 10.*tol) { return None }
    let count = fits[0].poles.len();
    let mut poles: Vec<Vec<V>> = (0..count).map(|i| fits.iter().map(|c| c.poles[i]).collect()).collect();
    let apart = poles[0].iter().zip(&n.poles[last]).map(|(p,q)| distance(*p,*q)).fold(0.,f64::max);
    if !(apart <= 10.*tol) { return None }
    poles[0] = n.poles[last].clone();
    let rate = ends.iter().map(|e| e.rate).fold(f64::INFINITY,f64::min);
    let next = Net::of(du,n.dv,fits[0].knots.iter().map(|t| t*by/rate).collect(),n.vknots.clone(),poles,n.weights.is_some().then(|| vec![w.clone();count]));
    let joined = n.joined_u(&next,10.*tol)?;
    let back = if high { joined } else { backward(&joined) };
    Some(if k == 0 { back } else { turned(&back) })
}
