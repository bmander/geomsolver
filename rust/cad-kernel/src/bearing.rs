//! **Whether a face of one solid bears on a face of another** (contract/intersection.md, "A face bears
//! on a face where the two share area"): the two lie on one surface, their materials on either side of
//! it, and a patch of it belongs to both. The patch is measured, and faces that do not bear are said to
//! stand how far apart, and where.
//!
//! **What they share is read off their edges.** Each edge of either is cut where it crosses the other's
//! and at the other's vertices, so each piece lies within the other face, off it, or along its edge.
//! Those within, and those along an edge with both faces to the one side, go round what is shared, and
//! its area is an integral round them (Green's theorem on a plane, a cylinder, a cone, a sphere, a ring,
//! a wall a curve sweeps and a spline's sheet): no mesh and no Boolean. Pieces that do not close up are a
//! reading that failed, and are refused. Two surfaces not known to be one bear nowhere where they are
//! shown to stand apart (`apart`), and are refused where they are not.
use crate::enclose::Enclosed;
use crate::geom::{Box3,Curve,Surface,V};
use crate::props::settled;
use crate::query::{crossings_in,enclosed_crossings,Feet,Located,Place};
use crate::ssi::same_over;
use crate::topo::{Brep,Coedge,EdgeCurve};
use crate::tolerant::ON_CURVE;
#[allow(unused_imports)]
use crate::util::fmath::Det;
use crate::util::part;
use crate::util::space::{add,cross,distance,dot,norm,scale,sub,unit};
use std::f64::consts::{PI,TAU};

/// What reading the faces came to.
#[derive(Clone,Debug,PartialEq)]
pub enum Bearing {
    /// They bear, over `area`, known to `within`; at least that where not `whole`, some two of them
    /// being on a surface what is shared on is not read.
    Bears { area: f64,within: f64,whole: bool },
    Off(Off),
    /// Not decided, and why.
    Unread(String),
}

/// Two faces that do not bear: how they stand where they are nearest, the gap there and the point of
/// each.
#[derive(Clone,Copy,Debug,PartialEq)]
pub struct Off { pub how: How,pub gap: f64,pub at: [V;2] }

#[derive(Clone,Copy,Debug,PartialEq)]
pub enum How {
    /// Apart, on two surfaces.
    Apart,
    /// Each lies `gap` past the other, within its material.
    Sunk,
    /// On one surface, materials on either side of it, and side by side: `gap` apart.
    Beside,
    /// On one surface, materials on either side of it, sharing a run of an edge and no area.
    Edge,
    /// On one surface, materials on either side of it, sharing a point and no area.
    Point,
    /// On one surface, their materials on the same side of it.
    SameWay,
    /// They meet, but not on one surface: their normals lean this far apart where they do (radians).
    Meets(f64),
}

/// The least part of a gap that must run along both faces' normals for each to be past the other.
const SQUARELY: f64 = 0.999;

/// The part of a step across a face's parameters below which the search for its nearest point stops:
/// thirty halvings, past which a distance no longer changes by what a report shows of it.
const SETTLED: f64 = 1e-9;

/// One of the two solids, and which of its faces are read.
struct Side<'a> { b: &'a Brep,loc: Located<'a>,feet: Feet }

impl<'a> Side<'a> {
    fn new(b: &'a Brep,tol: f64) -> Side<'a> { Side {b,loc:Located::new(b,tol),feet:Feet::default()} }
    fn foot(&mut self,fi: usize,p: V) -> Option<(f64,V)> { self.loc.face_foot(fi,p,&mut self.feet) }
    /// Face `fi`'s edges that bound it: neither its seams nor a pole.
    fn bounding(&self,fi: usize) -> Vec<(&'a Curve,&'a Coedge,[f64;2])> {
        let f = &self.b.faces()[fi];
        let seams = f.seams();
        f.loops.iter().flatten().filter(|c| !seams.contains(&c.edge)).filter_map(|c| {
            let e = &self.b.edges()[c.edge.index()];
            match &e.curve { EdgeCurve::Curve(k) => Some((k,c,e.t)),EdgeCurve::Degenerate => None }
        }).collect()
    }
    fn loosest(&self,fi: usize) -> f64 {
        self.b.faces()[fi].loops.iter().flatten().map(|c| self.b.edges()[c.edge.index()].tol()).fold(0.,f64::max)
    }
}

/// A stretch of an edge, walked `forward` along its curve or back, what it bounds to its left as seen
/// from the first face's outside.
struct Piece<'a> { curve: &'a Curve,t: [f64;2],forward: bool }

impl Piece<'_> {
    fn ends(&self) -> [V;2] {
        let [a,b] = self.t.map(|t| self.curve.point(t));
        if self.forward { [a,b] } else { [b,a] }
    }
    fn integral(&self,f: &dyn Fn(V,V) -> f64) -> f64 { self.settling(0.,f) }
    /// `integral`, settled no nearer than `floor`.
    fn settling(&self,floor: f64,f: &dyn Fn(V,V) -> f64) -> f64 {
        let whole = settled(self.t[0],self.t[1],8,floor,&mut |t| { let (p,d) = self.curve.d1(t); f(p,d) });
        if self.forward { whole } else { -whole }
    }
    fn length(&self) -> f64 { self.integral(&|_,d| norm(d)).abs() }
}

/// What two faces come to before any distance is asked of them.
enum Pair { Shares(f64,f64),Not(Rank),Unread(String) }

/// How two faces that share no area are said to stand, the more telling first where they are as near.
#[derive(Clone,Copy,PartialEq,PartialOrd)]
enum Rank { Edge(V),Touching,SameWay,Otherwise }

/// **Whether faces `fa` of `a` bear on faces `fb` of `b`**, both placed in one space. Two surfaces are
/// one where they stand within `contact` of each other over the faces, and an edge is read to that; to
/// `fine` instead where they are one to `fine`, so that what they share is known the better.
pub fn bearing(a: &Brep,fa: &[usize],b: &Brep,fb: &[usize],fine: f64,contact: f64) -> Bearing {
    let (sa,sb) = ([Side::new(a,fine),Side::new(a,contact)],[Side::new(b,fine),Side::new(b,contact)]);
    let (mut area,mut within,mut bears,mut unread) = (0.,0.,false,None);
    let mut off = Vec::new();
    for &i in fa { for &j in fb {
        match pair(&sa,i,&sb,j,fine,contact) {
            Pair::Shares(x,by) => { area += x; within += by; bears = true }
            Pair::Not(rank) => off.push((boxes_gap(sa[1].loc.face_box(i),sb[1].loc.face_box(j)),i,j,rank)),
            Pair::Unread(why) => { unread.get_or_insert(why); }
        }
    } }
    if bears { return Bearing::Bears {area,within,whole:unread.is_none()} }
    if let Some(why) = unread { return Bearing::Unread(why) }
    let [_,mut sa] = sa;
    let [_,mut sb] = sb;
    off.sort_by(|x,y| x.0.total_cmp(&y.0));
    let mut best: Option<(f64,Rank,Off)> = None;
    for (gap,i,j,rank) in off {
        if best.as_ref().is_some_and(|b| gap > b.0) { break }
        let Some(o) = stand(&mut sa,i,&mut sb,j,rank,contact) else { continue };
        let read = if o.gap <= contact { 0. } else { o.gap };
        if best.as_ref().is_none_or(|b| read < b.0 || (read == b.0 && rank < b.1)) { best = Some((read,rank,o)) }
    }
    best.map_or_else(|| Bearing::Unread("no point of either face could be read against the other".into()),|b| Bearing::Off(b.2))
}

fn boxes_gap(a: Box3,b: Box3) -> f64 { norm(std::array::from_fn(|k| (a.0[k]-b.1[k]).max(b.0[k]-a.1[k]).max(0.))) }

/// Whether `s` is of a kind no other of these kinds is the same as anywhere, over a part of `size`: not
/// a cone, a ball, a drum or a ring so nearly another of them that they part by no more than `tol`.
fn plain(s: &Surface,size: f64,tol: f64) -> bool {
    let bent = |r: f64| size*size > 8.*tol*r.abs();
    match *s {
        Surface::Plane(_) => true,
        Surface::Cylinder(_,r) | Surface::Sphere(_,r) => bent(r),
        Surface::Cone(_,_,half) => half.dsin().abs().min(half.dcos().abs())*size > tol,
        Surface::Torus(_,big,r) => big.abs() > tol && bent(big) && bent(r),
        _ => false,
    }
}

/// How readily what is shared on `s` is measured, the least first: in closed form, read along a
/// sheet, or not at all.
fn measured(s: &Surface) -> Option<u8> {
    match *s {
        Surface::Plane(_) | Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) => Some(0),
        Surface::Torus(_,big,r) if big > r.abs() => Some(1),
        Surface::Extrusion(..) => Some(1),
        Surface::BSpline(..) => Some(2),
        _ => None,
    }
}

/// `kind` with its article, as a reader is told it.
fn a_kind(s: &Surface) -> String {
    let k = s.kind();
    format!("{} {k}",if k.starts_with(['a','e','i','o','u']) { "an" } else { "a" })
}

fn pair(sa: &[Side;2],i: usize,sb: &[Side;2],j: usize,fine: f64,contact: f64) -> Pair {
    let (f,g) = (&sa[0].b.faces()[i],&sb[0].b.faces()[j]);
    let (x,y) = (sa[1].loc.face_box(i),sb[1].loc.face_box(j));
    let clear = boxes_gap(x,y) > ON_CURVE*contact;
    let size = sa[0].b.size().max(sb[0].b.size());
    let one = |tol: f64| {
        let shared: Box3 = (std::array::from_fn(|k| x.0[k].max(y.0[k])-tol),std::array::from_fn(|k| x.1[k].min(y.1[k])+tol));
        let both: Box3 = (std::array::from_fn(|k| x.0[k].min(y.0[k])),std::array::from_fn(|k| x.1[k].max(y.1[k])));
        same_over(&f.surface,&g.surface,tol,if clear { both } else { shared })
    };
    let at = if one(fine) { 0 } else if one(contact) { 1 } else {
        if clear || (plain(&f.surface,size,contact) && plain(&g.surface,size,contact)) { return Pair::Not(Rank::Otherwise) }
        if apart(&sa[1],i,&sb[1],j,ON_CURVE*contact) { return Pair::Not(Rank::Otherwise) }
        return Pair::Unread(format!("{} and {} are neither known to be one surface, made by one curve swept one way or of one \
            net, nor shown to stand apart",a_kind(&f.surface),a_kind(&g.surface)));
    };
    let (sa,sb) = (&sa[at],&sb[at]);
    let p = sa.bounding(i).first().map_or_else(|| f.surface.point([0.,0.]),|(c,_,t)| c.point(0.5*(t[0]+t[1])));
    let out = f.outward_gradient(p);
    if dot(out,g.outward_gradient(p)) >= 0. { return Pair::Not(Rank::SameWay) }
    if clear { return Pair::Not(Rank::Touching) }
    // the surface what they share is measured on, and which way the first face looks off it
    let Some((_,on)) = [&f.surface,&g.surface].into_iter().filter_map(|s| Some((measured(s)?,s))).min_by_key(|x| x.0) else {
        return Pair::Unread(format!("the two are on one surface, and what two faces on {} share is not measured",a_kind(&f.surface)))
    };
    let tol = if at == 0 { fine } else { contact }.max(sa.loosest(i)).max(sb.loosest(j));
    match shared(sa,i,sb,j,on,out,p,size,tol) { Ok(pair) => pair,Err(why) => Pair::Unread(why) }
}

/// Faces `i` and `j`, on one surface and facing opposite ways: the area they share, or how they touch.
fn shared(sa: &Side,i: usize,sb: &Side,j: usize,on: &Surface,out: V,seen: V,size: f64,tol: f64) -> Result<Pair,String> {
    let (ea,eb) = (sa.bounding(i),sb.bounding(j));
    let mut kept: Vec<Piece> = Vec::new();
    let mut along: Option<V> = None;
    for (mine,theirs,other,fo,first) in [(&ea,&eb,sb,j,true),(&eb,&ea,sa,i,false)] {
        for &(curve,use_,t) in mine {
            // (what the first face bounds is to its left; the second, seen from the first's outside, is
            // seen from within its material, and what it bounds is to its right)
            let forward = use_.reversed != first;
            for t in cut(curve,t,theirs,on,tol)? {
                let piece = Piece {curve,t,forward};
                let [s,e] = t;
                let places = [0.25,0.5,0.75].map(|w| other.loc.face_place(fo,curve.point(s+w*(e-s))));
                let has = |p: Place| places.contains(&p);
                match (has(Place::In),has(Place::Out)) {
                    (true,true) => return Err("an edge of one could not be parted at the other's edges".into()),
                    (true,false) => kept.push(piece),
                    (false,true) => {}
                    // along the other's edge: kept once, and only where both lie to the one side
                    (false,false) if first => {
                        let (p,d) = curve.d1(0.5*(s+e));
                        let d = if forward { d } else { scale(d,-1.) };
                        let near = theirs.iter().map(|&(c,u,_)| (u,c,other.loc.nearest(u.edge.raw(),p)))
                            .min_by(|x,y| x.2.1.total_cmp(&y.2.1));
                        let Some((u,c,(at,_))) = near else { continue };
                        let along_theirs = dot(d,c.tangent(at));
                        // (theirs walked with what it bounds to its left, as seen from the first's outside)
                        if (along_theirs > 0.) == u.reversed { kept.push(piece) } else { along.get_or_insert(p); }
                    }
                    (false,false) => {}
                }
            }
        }
    }
    let touching = || Pair::Not(along.map_or(Rank::Touching,Rank::Edge));
    if kept.is_empty() {
        // both the whole ball, or nothing of either within the other
        return Ok(match *on {
            Surface::Sphere(_,r) if ea.is_empty() && eb.is_empty() => { let all = 4.*PI*r*r; Pair::Shares(all,all*2.*tol/r.abs()) }
            // (or the whole ring)
            Surface::Torus(_,big,r) if ea.is_empty() && eb.is_empty() => {
                let all = 4.*PI*PI*big*r.abs();
                Pair::Shares(all,all*tol*(1./r.abs()+1./big))
            }
            _ => touching(),
        });
    }
    let open = closed(&kept,ON_CURVE*4.*tol).ok_or("the edges of what they share do not close up")?;
    let (area,length) = (round(&kept,on,out,seen,tol)?,kept.iter().map(Piece::length).sum::<f64>());
    // (each edge known to the tolerance across itself, and a gap between two of them closed by a
    // stretch that sweeps no more than the part's size)
    let within = length*tol+open*size;
    if !area.is_finite() { return Err("the area they share could not be measured".into()) }
    let area = match *on {
        Surface::Sphere(_,r) => { let all = 4.*PI*r*r; if area < -within { area.rem_euclid(all) } else { area } }
        Surface::Torus(_,big,r) => { let all = 4.*PI*PI*big*r.abs(); if area < -within { area.rem_euclid(all) } else { area } }
        _ => area,
    };
    if area < -within { return Err("the edges of what they share go round it the wrong way".into()) }
    Ok(if area > within { Pair::Shares(area,within) } else { touching() })
}

/// The stretches of an edge between the places it crosses `others` or passes an end of one.
fn cut(curve: &Curve,t: [f64;2],others: &[(&Curve,&Coedge,[f64;2])],on: &Surface,tol: f64) -> Result<Vec<[f64;2]>,String> {
    let reach = ON_CURVE*tol;
    let mut at = Vec::new();
    let mine = curve.bounds(t);
    for &(c,_,s) in others {
        if boxes_gap(mine,c.bounds(s)) > 2.*reach { continue }
        for p in s.map(|s| c.point(s)) {
            let near = nearest_on(curve,t,p);
            if distance(curve.point(near),p) <= reach { at.push(near) }
        }
        let met = match crossings_in(on,curve,t,c,s,tol).map_err(|e| e.to_string())? {
            Some(met) => Some(met),
            None => enclosed_crossings(curve,t,c,s,tol),
        };
        match met {
            Some(met) => at.extend(met.into_iter().map(|m| m.0)),
            // one that runs along the other parts from it at an end of either, already read
            None => {
                let beside = (0..=32).filter(|&k| {
                    let p = curve.point(t[0]+(t[1]-t[0])*k as f64/32.);
                    distance(c.point(nearest_on(c,s,p)),p) <= reach
                }).count();
                if beside < 3 { return Err("where an edge of one crosses an edge of the other could not be read".into()) }
            }
        }
    }
    at.retain(|x| *x > t[0] && *x < t[1]);
    at.push(t[1]);
    at.sort_by(f64::total_cmp);
    let mut out: Vec<[f64;2]> = Vec::new();
    let mut from = t[0];
    for x in at {
        // (a stretch no longer than the reach is a place read twice; the last runs on over it)
        let ends = distance(curve.point(from),curve.point(x)).max(distance(curve.point(from),curve.point(0.5*(from+x))));
        if ends <= reach {
            if x == t[1] { if let Some([_,end]) = out.last_mut() { *end = x } }
            continue
        }
        out.push([from,x]);
        from = x;
    }
    Ok(out)
}

/// The parameter of the point of `curve` over `t` nearest `p`.
fn nearest_on(curve: &Curve,t: [f64;2],p: V) -> f64 {
    let x = curve.inverse(p);
    let x = curve.period().map_or(x,|period| crate::geom::around(x,t[0],period));
    let inside = (x >= t[0] && x <= t[1]).then_some(x);
    t.into_iter().chain(inside).min_by(|&a,&b| distance(curve.point(a),p).total_cmp(&distance(curve.point(b),p))).unwrap_or(t[0])
}

/// The gaps between the pieces' ends, each piece's end with the start of the next, summed; none where
/// some end has no start left within `reach`.
fn closed(pieces: &[Piece],reach: f64) -> Option<f64> {
    let ends: Vec<[V;2]> = pieces.iter().map(Piece::ends).collect();
    let mut left: Vec<V> = ends.iter().map(|e| e[0]).collect();
    let mut open = 0.;
    for [_,z] in ends {
        let (k,d) = left.iter().map(|&p| distance(p,z)).enumerate().min_by(|a,b| a.1.total_cmp(&b.1))?;
        if d > reach { return None }
        open += d;
        left.swap_remove(k);
    }
    Some(open)
}

/// The area `pieces` go round on `on`, to their left as seen from `out` (the way off the surface at
/// `seen`): the integral round them of a form whose rate over the surface is its area. On a ball it is
/// known up to the whole of it, as it is on a ring.
fn round(pieces: &[Piece],on: &Surface,out: V,seen: V,tol: f64) -> Result<f64,String> {
    let sum = |f: &dyn Fn(V,V) -> f64| pieces.iter().map(|p| p.integral(f)).sum::<f64>();
    Ok(match *on {
        Surface::Plane(_) => {
            let (n,c) = (unit(out),pieces[0].ends()[0]);
            0.5*sum(&|p,d| dot(n,cross(sub(p,c),d)))
        }
        Surface::Cylinder(f,r) => {
            let q = f.local(seen);
            let way = dot(f.dir_local(out),[q[0],q[1],0.]).signum();
            let c = f.local(pieces[0].ends()[0])[2];
            way*r.abs()*sum(&|p,d| { let (p,d) = (f.local(p),f.dir_local(d)); -(p[2]-c)*(p[0]*d[1]-p[1]*d[0])/(p[0]*p[0]+p[1]*p[1]) })
        }
        Surface::Cone(f,_,half) => {
            // (flattened along its axis, a nappe is as much smaller all over)
            let way = dot(f.z,out).signum();
            way*0.5/half.dsin().abs()*sum(&|p,d| { let (p,d) = (f.local(p),f.dir_local(d)); p[0]*d[1]-p[1]*d[0] })
        }
        Surface::Sphere(f,r) => {
            let way = dot(sub(seen,f.o),out).signum();
            let r = r.abs();
            // (read about an axis whose far pole stands clear of every edge, where the form is singular)
            let near = |pole: V| pieces.iter().flat_map(|p| (0..=16).map(|k| p.curve.point(p.t[0]+(p.t[1]-p.t[0])*k as f64/16.)))
                .map(|p| distance(p,pole)).fold(f64::INFINITY,f64::min);
            let ways = (0..27).map(|k| [k%3-1,k/3%3-1,k/9-1].map(f64::from)).filter(|w| norm(*w) > 0.).map(unit);
            let far = ways.map(|w| (near(add(f.o,scale(w,-r))),w)).max_by(|a,b| a.0.total_cmp(&b.0)).map_or(f.z,|w| w.1);
            way*r*sum(&|p,d| { let q = sub(p,f.o); dot(far,cross(q,d))/(r+dot(far,q)) })
        }
        // a wall a curve sweeps, unrolled: its length along the curve by its height along the sweep
        Surface::Extrusion(f,_) => {
            let way = dot(on.gradient(seen),out).signum();
            let c = pieces[0].ends()[0];
            -way*sum(&|p,d| dot(sub(p,c),f.z)*dot(cross(f.z,unit(on.gradient(p))),d))
        }
        Surface::Torus(f,big,r) => return ring(pieces,f,big,r.abs(),out,seen),
        Surface::BSpline(..) => return sheet(pieces,on,out,seen,tol),
        _ => f64::NAN,
    })
}

/// How wide a stretch of a ring's angle must be clear of every edge for it to be cut open there.
const CLEAR: f64 = 1e-3;

/// `round` on the ring `f`, `big`, `r`: cut open along a circle of it no piece comes to, round its
/// tube or along it, the integral of `r (R + r cos v)` from there. What is shared may cross the cut,
/// by the whole of the circle, for no edge parts it there: the area is then the whole ring's short.
fn ring(pieces: &[Piece],f: crate::geom::Frame,big: f64,r: f64,out: V,seen: V) -> Result<f64,String> {
    // the angles along the ring and round its tube, and the distance from its axis
    let at = |p: V| { let q = f.local(p); let m = q[0].dhypot(q[1]); ([q[1].datan2(q[0]),q[2].datan2(m-big)],m) };
    let way = { let (_,m) = at(seen); let q = f.local(seen); let k = (m-big)/m; dot(f.dir_local(out),[q[0]*k,q[1]*k,q[2]]).signum() };
    let Some((k,from)) = [1,0].into_iter().find_map(|k| Some((k,open(pieces,&|p| at(p).0[k])?))) else {
        return Err("what the two share on a ring is bounded all the way round both its ways, and is not measured".into())
    };
    Ok(way*pieces.iter().map(|piece| piece.integral(&|p,d| {
        let (angles,m) = at(p);
        let (q,d) = (f.local(p),f.dir_local(d));
        let x = (angles[k]-from).rem_euclid(TAU);
        let dm = (q[0]*d[0]+q[1]*d[1])/m;
        if k == 1 {
            let along = (q[0]*d[1]-q[1]*d[0])/(m*m);
            -r*(big*x+r*((from+x).dsin()-from.dsin()))*along
        } else {
            let (h,z) = (m-big,q[2]);
            x*r*(big+r*angles[1].dcos())*(h*d[2]-z*dm)/(h*h+z*z)
        }
    })).sum::<f64>())
}

/// An angle no piece comes to, by `angle` of its points: the middle of the widest stretch free of them.
fn open(pieces: &[Piece],angle: &dyn Fn(V) -> f64) -> Option<f64> {
    const ALONG: usize = 64;
    // each step's stretch of the angle, as wide again either way for what it bows past its ends
    let mut held: Vec<[f64;2]> = Vec::new();
    for p in pieces {
        let at = |k: usize| angle(p.curve.point(p.t[0]+(p.t[1]-p.t[0])*k as f64/ALONG as f64));
        for k in 0..ALONG {
            let (a,b) = (at(k),at(k+1));
            let b = a+(b-a)-TAU*((b-a)/TAU).round();
            let (lo,hi) = (a.min(b),a.max(b));
            let from = (2.*lo-hi).rem_euclid(TAU);
            held.push([from,from+3.*(hi-lo)]);
        }
    }
    held.sort_by(|a,b| a[0].total_cmp(&b[0]));
    // (round once more, a stretch past the turn's end holding the start of the next)
    let (mut best,mut to) = ((0.,0.),held.iter().map(|h| h[1]).fold(f64::NEG_INFINITY,f64::max)-TAU);
    for [lo,hi] in held {
        if lo-to > best.0 { best = (lo-to,0.5*(lo+to)) }
        to = to.max(hi);
    }
    (best.0 > CLEAR).then_some(best.1)
}

/// `round` on a spline's sheet: along each piece the area under it, from the sheet's first side in `v`
/// to the piece, by its rate along `u`. Each is settled to a tenth of what an edge known to `tol`
/// across itself leaves of it. One closed in `v`, or drawn in to a point at its last side, is not read:
/// what lies past that side bounds nothing said here.
fn sheet(pieces: &[Piece],on: &Surface,out: V,seen: V,tol: f64) -> Result<f64,String> {
    let Surface::BSpline(_,net) = on else { return Ok(f64::NAN) };
    let [[u0,u1],[v0,v1]] = net.domain();
    let ends: Vec<[V;2]> = (0..=4).map(|k| { let u = u0+(u1-u0)*f64::from(k)/4.; [net.point(u,v0),net.point(u,v1)] }).collect();
    if ends.iter().all(|e| distance(e[0],e[1]) <= ON_CURVE*tol) { return Err("the two are on one sheet closed on itself, on which what they share is not measured".into()) }
    if ends.iter().all(|e| distance(e[1],ends[0][1]) <= ON_CURVE*tol) { return Err("the two are on one sheet drawn in to a point, on which what they share is not measured".into()) }
    let way = dot(on.gradient(seen),out).signum();
    let under = |uv: [f64;2]| {
        let v = uv[1].clamp(v0,v1);
        let mut stops = vec![v0];
        stops.extend(on.breaks(1,[v0,v]));
        stops.push(v);
        stops.windows(2).map(|w| settled(w[0],w[1],1,0.,&mut |v| { let (_,su,sv) = net.d1(uv[0],v); norm(cross(su,sv)) })).sum::<f64>()
    };
    Ok(-way*pieces.iter().map(|p| {
        let floor = 0.1*tol*p.length();
        let foot = std::cell::Cell::new(on.inverse(p.curve.point(p.t[0])));
        p.settling(floor,&|x,d| {
            let uv = on.inverse_near(x,foot.get());
            foot.set(uv);
            let du = crate::topo::in_parameters(on,uv,d)[0];
            if du == 0. { 0. } else { under(uv)*du }
        })
    }).sum::<f64>())
}

/// A box of every point of `s` over a stretch of its parameters, where its enclosure proves one.
fn boxed(s: &Surface,over: [[f64;2];2]) -> Option<Box3> {
    let p = s.enclose(over);
    let [x,y,z] = p.at.map(|x| x.bounds());
    let (x,y,z) = (x?,y?,z?);
    p.proved.then_some(([x[0],y[0],z[0]],[x[1],y[1],z[1]]))
}

/// A stretch of `s`'s parameters holding every point of it in the box `b`: the whole of each way that
/// is bounded or comes round, and as far along the others as the box reaches. None of a kind it is not
/// written for.
fn over(s: &Surface,b: Box3) -> Option<[[f64;2];2]> {
    let corners = |b: Box3,f: crate::geom::Frame,k: usize| (0..8).map(|n| f.local(std::array::from_fn(|i| if n>>i&1 == 0 { b.0[i] } else { b.1[i] }))[k])
        .fold([f64::INFINITY,f64::NEG_INFINITY],|[lo,hi],x| [lo.min(x),hi.max(x)]);
    Some(match s {
        Surface::Plane(f) => [corners(b,*f,0),corners(b,*f,1)],
        Surface::Cylinder(f,_) => [[0.,TAU],corners(b,*f,2)],
        Surface::Cone(f,_,a) => { let c = a.dcos(); [[0.,TAU],corners(b,*f,2).map(|z| z/c)] }
        Surface::Sphere(..) => [[0.,TAU],[-PI/2.,PI/2.]],
        Surface::Torus(..) => [[0.,TAU],[0.,TAU]],
        Surface::Extrusion(f,c) => {
            // (the curve need not lie at the level its frame's origin does)
            let along = crate::geom::curve_domain(c)?;
            let (z,from) = (corners(b,*f,2),corners(boxed(s,[along,[0.,0.]])?,*f,2));
            [along,[z[0]-from[1],z[1]-from[0]]]
        }
        Surface::BSpline(_,n) => n.domain(),
        _ => return None,
    })
}

/// **Whether two faces are shown to stand farther apart than `by`**: the whole of each one's surface its
/// box reaches (`over`) halved across its parameters, the parts clear of their own face's box let go, and
/// the pairs whose boxes stand that far apart, until none is left. What is not shown within its budget is
/// not said.
fn apart(sa: &Side,i: usize,sb: &Side,j: usize,by: f64) -> bool {
    const PAIRS: usize = 1 << 16;
    type Part = ([[f64;2];2],Box3);
    let (f,g) = (&sa.b.faces()[i].surface,&sb.b.faces()[j].surface);
    let holds = [sa.loc.face_box(i),sb.loc.face_box(j)];
    let whole = |s: &Side,fi: usize,on: &Surface,face: Box3| -> Option<Part> {
        let o = over(on,face)?;
        // (a face past the end of its curve or its net, run on there, is no part of what is boxed)
        let (drawn,round) = (s.loc.parameter_box(fi),on.periods());
        if matches!(on,Surface::Extrusion(..) | Surface::BSpline(..)) && (0..2).any(|k| round[k].is_none() && {
            let slack = part::PARAM_SLACK*(o[k][1]-o[k][0]);
            drawn[0][k] < o[k][0]-slack || drawn[1][k] > o[k][1]+slack
        }) { return None }
        Some((o,boxed(on,o)?))
    };
    let (Some(a),Some(b)) = (whole(sa,i,f,holds[0]),whole(sb,j,g,holds[1])) else { return false };
    let wide = |b: &Box3| distance(b.0,b.1);
    let halves = |s: &Surface,(over,bx): Part| -> Option<[Part;2]> {
        // the way whose half is the smaller in space
        let cut = |k: usize| -> Option<[Part;2]> {
            let m = 0.5*(over[k][0]+over[k][1]);
            let (mut x,mut y) = (over,over);
            (x[k][1],y[k][0]) = (m,m);
            Some([(x,boxed(s,x)?),(y,boxed(s,y)?)])
        };
        let size = |h: &[Part;2]| wide(&h[0].1).max(wide(&h[1].1));
        let best = match (cut(0),cut(1)) { (Some(a),Some(b)) => if size(&a) <= size(&b) { a } else { b },(a,b) => a.or(b)? };
        (wide(&bx) > by).then_some(best)
    };
    let mut left = vec![(a,b)];
    for _ in 0..PAIRS {
        let Some((a,b)) = left.pop() else { return true };
        if boxes_gap(a.1,b.1) > by || boxes_gap(a.1,holds[0]) > 0. || boxes_gap(b.1,holds[1]) > 0. { continue }
        if wide(&a.1) >= wide(&b.1) {
            let Some(h) = halves(f,a) else { return false };
            left.extend(h.map(|a| (a,b)));
        } else {
            let Some(h) = halves(g,b) else { return false };
            left.extend(h.map(|b| (a,b)));
        }
    }
    false
}

/// How face `i` stands to face `j`, where they come nearest.
fn stand(sa: &mut Side,i: usize,sb: &mut Side,j: usize,rank: Rank,contact: f64) -> Option<Off> {
    if let Rank::Edge(p) = rank { return Some(Off {how:How::Edge,gap:0.,at:[p,p]}) }
    let (gap,p,q) = least(sa,i,sb,j)?;
    let how = match rank {
        Rank::SameWay => How::SameWay,
        Rank::Touching => if gap > contact { How::Beside } else { How::Point },
        _ => {
            let normal = |s: &Side,k: usize,p: V| Some(unit(s.b.faces()[k].outward_gradient(p))).filter(|n| n.iter().all(|x| x.is_finite()));
            match (normal(sa,i,p),normal(sb,j,q)) {
                (Some(n),Some(m)) if gap <= contact => { let m = scale(m,-1.); How::Meets(norm(cross(n,m)).datan2(dot(n,m))) }
                (Some(n),Some(m)) if dot(sub(q,p),n) < -SQUARELY*gap && dot(sub(p,q),m) < -SQUARELY*gap => How::Sunk,
                _ => How::Apart,
            }
        }
    };
    Some(Off {how,gap,at:[p,q]})
}

/// **The least distance found between two faces, and the point of each**: along every edge of either
/// and over the inside of either, from the nearest of points spread over them, closed on. What a
/// refutation says of how far, and no part of what refutes: it is between two points of the faces, so
/// never less than the least there is.
fn least(sa: &mut Side,i: usize,sb: &mut Side,j: usize) -> Option<(f64,V,V)> {
    let x = nearest_from(sa,i,sb,j);
    let y = nearest_from(sb,j,sa,i).map(|(d,p,q)| (d,q,p));
    x.into_iter().chain(y).min_by(|a,b| a.0.total_cmp(&b.0))
}

/// The nearest of the points of face `i` to face `j`: that distance, the point and its foot.
fn nearest_from(s: &Side,i: usize,other: &mut Side,j: usize) -> Option<(f64,V,V)> {
    const ALONG: usize = 24;
    const ACROSS: usize = 9;
    const BEST: usize = 3;
    let mut best: Option<(f64,V,V)> = None;
    let mut read = |p: V| -> f64 {
        let Some((d,q)) = other.foot(j,p) else { return f64::INFINITY };
        if best.as_ref().is_none_or(|b| d < b.0) { best = Some((d,p,q)) }
        d
    };
    for (curve,_,[a,b]) in s.bounding(i) {
        let at = |k: usize| a+(b-a)*k as f64/ALONG as f64;
        let ds: Vec<f64> = (0..=ALONG).map(|k| read(curve.point(at(k)))).collect();
        let mut low: Vec<usize> = (0..=ALONG).filter(|&k| (k == 0 || ds[k] <= ds[k-1]) && (k == ALONG || ds[k] <= ds[k+1])).collect();
        low.sort_by(|&x,&y| ds[x].total_cmp(&ds[y]));
        for &k in low.iter().take(BEST) {
            let (mut lo,mut hi) = (at(k.saturating_sub(1)),at((k+1).min(ALONG)));
            for _ in 0..60 {
                let (c,d) = (lo+(hi-lo)/3.,hi-(hi-lo)/3.);
                if read(curve.point(c)) <= read(curve.point(d)) { hi = d } else { lo = c }
            }
        }
    }
    let surface = &s.b.faces()[i].surface;
    let [lo,hi] = s.loc.parameter_box(i);
    let step: [f64;2] = std::array::from_fn(|k| (hi[k]-lo[k])/ACROSS as f64);
    let mut inside: Vec<(f64,[f64;2])> = (0..ACROSS*ACROSS)
        .map(|n| [lo[0]+step[0]*((n%ACROSS) as f64+0.5),lo[1]+step[1]*((n/ACROSS) as f64+0.5)])
        .filter(|&uv| s.loc.holds_parameters(i,uv)).map(|uv| (read(surface.point(uv)),uv)).collect();
    inside.sort_by(|a,b| a.0.total_cmp(&b.0));
    for &(mut d,mut uv) in inside.iter().take(BEST) {
        let mut h = 0.5;
        while h > SETTLED {
            let next = [[1.,0.],[-1.,0.],[0.,1.],[0.,-1.]].into_iter()
                .map(|w: [f64;2]| [uv[0]+w[0]*h*step[0],uv[1]+w[1]*h*step[1]])
                .filter(|&uv| s.loc.holds_parameters(i,uv))
                .map(|uv| (read(surface.point(uv)),uv)).min_by(|a,b| a.0.total_cmp(&b.0));
            match next { Some(n) if n.0 < d => (d,uv) = n,_ => h *= 0.5 }
        }
    }
    best
}
