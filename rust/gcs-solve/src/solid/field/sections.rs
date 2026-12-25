//! A drafted prism of any loop (#607, #588): its section at depth `w` is its profile moved
//! `|w| tan draft` into its material, each side along its own normal — a line square to itself, an
//! arc's radius less or more, each corner where its moved sides meet (`build::drafted`'s
//! `offset`, the same section the exact kernel lofts). A convex loop of lines and whole circles is
//! read exactly by its profile's field moved (`PlanarField::draftable`); every other loop is read
//! here, at a point, as the signed distance to its section at the point's depth, divided by the
//! most the section's boundary can move per unit of depth together with a unit across it — so the
//! field stays one-Lipschitz, its zero the drafted sides themselves.
#[allow(unused_imports)]
use crate::fmath::Det;
use crate::solid::surface::Edge;
use std::f64::consts::{PI,TAU};

use crate::brep::plane2::{add,cross,dot,left,meet,norm as length,scale,sub,unit,Carrier,Touch};

type P = [f64;2];

/// How many steps of the draft a corner's speed is read at (`Sections::new`).
const CORNER_STEPS: usize = 16;

/// The loops of a drafted prism's profile, each walked with its material on its left (the outer
/// counter-clockwise, a hole clockwise), and how its sections are read.
#[derive(Clone,Debug)]
pub(crate) struct Sections {
    loops: Vec<Vec<Edge>>,
    /// Each loop's corners as the move takes them, the one where step `k` starts at `k`: where both
    /// sides are lines (or go on tangent), its point and the way it moves per unit of offset;
    /// otherwise solved where the moved sides meet (`meet`).
    corners: Vec<Vec<Option<(P,P)>>>,
    /// The draft's tangent: positive moves every side into the material as the depth grows.
    taper: f64,
    /// The most the field changes per unit length in space: the section's boundary moving at most
    /// `mitre` per unit of offset, an offset `taper` per unit of depth.
    lipschitz: f64,
    /// The most a corner, or any point of a side, moves per unit of offset.
    mitre: f64,
    /// The farthest of the prism's depths from the profile's plane: past it the field reads the
    /// section there, a section farther out having perhaps lost an edge.
    deepest: f64,
    /// How far any section within the prism's depths reaches from the profile's origin.
    reach: f64,
}

/// A step's unit tangent, the way it is walked, at fraction `t` of it.
fn tangent(e: &Edge,t: f64) -> P { unit(e.tangent(t)) }

/// The root of two carriers' meeting nearest `near`.
fn nearest(a: Carrier,b: Carrier,near: P) -> Option<P> {
    meet(a,b,Touch::Exact)?.into_iter().min_by(|x,y| length(sub(*x,near)).total_cmp(&length(sub(*y,near))))
}

/// A profile's loops (the first its outer loop, the rest holes, in any order and direction, each
/// closed) each walked with its material on its left: the outer counter-clockwise, a hole
/// clockwise.
fn oriented(loops: &[Vec<Edge>]) -> Result<Vec<Vec<Edge>>,String> {
    loops.iter().enumerate().map(|(k,l)| {
        let edges = super::profile::ordered(l,0.)?;
        let area: f64 = edges.iter().map(Edge::area_twice).sum();
        if !(area.abs() > 0.) { return Err("a profile's loop encloses nothing".to_string()) }
        let ccw = k == 0;
        Ok(if (area > 0.) == ccw { edges } else { edges.into_iter().rev().map(Edge::reversed).collect() })
    }).collect()
}

impl Sections {
    /// The loops of a profile (the first its outer loop, the rest holes, in any order and
    /// direction, each closed) drafted by `angle` (radians) over depths `range`: refused where an
    /// edge is no line or arc, or a section within the range loses an edge or a corner.
    pub(crate) fn new(loops: &[Vec<Edge>],angle: f64,range: [f64;2]) -> Result<Sections,String> {
        let taper = angle.dtan();
        if loops.iter().flatten().any(|e| matches!(e,Edge::Conic {..})) {
            return Err("the field reads a drafted prism whose sides are lines and arcs".into())
        }
        let out = oriented(loops)?;
        let deepest = range[0].abs().max(range[1].abs());
        let corners = out.iter().map(|l| {
            let n = l.len();
            (0..n).map(|k| {
                let (a,b) = (&l[(k+n-1)%n],&l[k]);
                let c = b.endpoints()[0];
                let (ta,tb) = (tangent(a,1.),tangent(b,0.));
                if cross(ta,tb).abs() <= 1e-9 && dot(ta,tb) > 0. { return Some((c,left(tb))) }
                let (Edge::Line {..},Edge::Line {..}) = (a,b) else { return None };
                // the moved lines cross a unit of offset along this from the corner
                nearest(Carrier::Line {p:left(ta),d:ta},Carrier::Line {p:left(tb),d:tb},add(left(ta),left(tb))).map(|m| (c,m))
            }).collect()
        }).collect();
        let mut s = Sections {loops:out,corners,taper,lipschitz:1.,mitre:1.,deepest,reach:0.};
        let far = deepest*taper;
        // every section within the depths keeps its edges, so the farthest does
        let moved = s.section(far).map_err(|e| format!("the field reads a drafted prism's section at its far end: {e}"))?;
        let mut mitre: f64 = 1.;
        let mut reach: f64 = 0.;
        for e in s.loops.iter().chain(&moved).flatten() { reach = reach.max(e.reach()); }
        // Two sides moved a unit each along its normal move their corner a unit over the cosine of
        // half the turn between them: everywhere the same between lines, and between arcs, or an arc
        // and a line aslant, changing as the corner goes, so read along the way and not by how far
        // the corner has come at the end (a little slow, where it speeds up).
        for step in 0..=CORNER_STEPS {
            let Ok(at) = s.section(far*step as f64/CORNER_STEPS as f64) else { continue };
            for l in at.iter().filter(|l| l.len() > 1) { for k in 0..l.len() {
                let turn = dot(tangent(&l[(k+l.len()-1)%l.len()],1.),tangent(&l[k],0.));
                mitre = mitre.max((2./(1.+turn).max(f64::MIN_POSITIVE)).sqrt());
            } }
        }
        s.mitre = 1.05*mitre;
        s.lipschitz = 1_f64.dhypot(s.mitre*taper);
        s.reach = reach*1.01+far.abs()*mitre;
        Ok(s)
    }

    /// Each loop moved `d` into its material: every side along its own normal, each corner where
    /// its moved sides meet, refused where a side the move takes to nothing or turns round.
    pub(crate) fn section(&self,d: f64) -> Result<Vec<Vec<Edge>>,String> {
        (0..self.loops.len()).map(|l| (0..self.loops[l].len()).map(|k| self.moved(l,k,d)).collect()).collect()
    }

    /// Where loop `l`'s corner `k` (where its step `k` starts) is moved `d` into the material.
    fn corner(&self,l: usize,k: usize,d: f64) -> Result<P,String> {
        if let Some((c,m)) = self.corners[l][k] { return Ok(add(c,scale(m,d))) }
        let edges = &self.loops[l];
        let n = edges.len();
        let (a,b) = (&edges[(k+n-1)%n],&edges[k]);
        let c = b.endpoints()[0];
        let carrier = |e: &Edge| match *e {
            Edge::Line {a,b,..} => { let t = unit(sub(b,a)); Carrier::Line {p:add(a,scale(left(t),d)),d:t} }
            // the material is left of travel: toward the centre counter-clockwise
            Edge::Arc {center,radius,sweep,..} => Carrier::Circle {c:center,r:radius-d*sweep.signum()},
            Edge::Conic {..} => unreachable!("refused when read"),
        };
        let near = add(c,scale(add(left(tangent(a,1.)),left(tangent(b,0.))),d/2.));
        nearest(carrier(a),carrier(b),near).ok_or_else(|| "a draft parts two sides that meet at a corner".to_string())
    }

    /// Loop `l`'s step `k` moved `d` into the material, between its moved corners.
    fn moved(&self,l: usize,k: usize,d: f64) -> Result<Edge,String> {
        if d == 0. { return Ok(self.loops[l][k].clone()) }
        let n = self.loops[l].len();
        self.between(l,k,d,self.corner(l,k,d)?,self.corner(l,(k+1)%n,d)?)
    }

    /// Loop `l`'s step `k` moved `d` into the material, from its moved corner `p` to `q`.
    fn between(&self,l: usize,k: usize,d: f64,p: P,q: P) -> Result<Edge,String> {
        let edges = &self.loops[l];
        let e = &edges[k];
        if let [Edge::Arc {center,radius,start,sweep,..}] = edges[..] {
            let r = radius-d*sweep.signum();
            if !(r > 0.) { return Err("a draft takes a circle to nothing".into()) }
            let p = [center[0]+r*start.dcos(),center[1]+r*start.dsin()];
            return Ok(Edge::Arc {center,radius:r,start,sweep,ends:[p,p]})
        }
        match *e {
            Edge::Line {a,b,..} => {
                if (q[0]-p[0])*(b[0]-a[0])+(q[1]-p[1])*(b[1]-a[1]) <= 0. { return Err("a draft takes a side to nothing".into()) }
                Ok(Edge::Line {a:p,b:q,axis:false})
            }
            Edge::Arc {center,radius,start,sweep,..} => {
                let r = radius-d*sweep.signum();
                if !(r > 0.) { return Err("a draft takes an arc to nothing".into()) }
                let angle = |x: P| (x[1]-center[1]).datan2(x[0]-center[0]);
                // the moved arc's ends about the original's, its sweep the same way round
                let s0 = start+((angle(p)-start+PI).rem_euclid(TAU)-PI);
                let end = start+sweep;
                let s1 = end+((angle(q)-end+PI).rem_euclid(TAU)-PI);
                let turn = s1-s0;
                if turn*sweep <= 0. { return Err("a draft takes an arc to nothing".into()) }
                Ok(Edge::Arc {center,radius:r,start:s0,sweep:turn,ends:[p,q]})
            }
            Edge::Conic {..} => unreachable!("refused when read"),
        }
    }

    /// The field at a point of the profile's plane `p` and depth `w`: the signed distance to the
    /// section there (negative inside), or at the farthest of the depths past it, over the Lipschitz
    /// bound; and the edge nearest, counted across the loops in order.
    pub(crate) fn value_piece(&self,p: P,w: f64) -> (f64,usize) {
        let d = w.abs().min(self.deepest)*self.taper;
        let (mut best,mut piece,mut crossings,mut i) = (f64::INFINITY,0,0,0);
        for l in 0..self.loops.len() {
            let n = self.loops[l].len();
            // each corner moved once, carried from the step it ends to the one it starts
            let first = self.corner(l,0,d);
            let mut at = first.clone();
            for k in 0..n {
                let next = if k+1 < n { self.corner(l,k+1,d) } else { first.clone() };
                // (every section within the depths keeps its edges: refused at construction)
                let e = match (d == 0.,&at,&next) {
                    (false,Ok(a),Ok(b)) => self.between(l,k,d,*a,*b).ok(),
                    _ => None,
                }.unwrap_or_else(|| self.loops[l][k].clone());
                at = next;
                let x = e.distance(p);
                if x < best { best = x; piece = i; }
                crossings += e.crossings(p);
                i += 1;
            }
        }
        (if crossings%2 == 1 { -best } else { best }/self.lipschitz,piece)
    }

    pub(crate) fn value(&self,p: P,w: f64) -> f64 { self.value_piece(p,w).0 }

    /// What the field is nowhere below and nowhere above on the segment from `p` at depth `wp` to `q`
    /// at depth `wq` (`chord.rs`).
    pub(crate) fn along(&self,p: P,wp: f64,q: P,wq: f64) -> Option<[f64;2]> {
        // the section moves evenly along a stretch between the profile's plane and an end, and is
        // still past an end: read apart where the segment passes from one to another
        for turn in [0.,self.deepest,-self.deepest] {
            if (wp-turn)*(wq-turn) < 0. {
                let m = add(p,scale(sub(q,p),(wp-turn)/(wp-wq)));
                let (a,b) = (self.along(p,wp,m,turn)?,self.along(m,turn,q,wq)?);
                return Some([a[0].min(b[0]),a[1].max(b[1])]);
            }
        }
        let d = [wp,wq].map(|w| w.abs().min(self.deepest)*self.taper);
        let path = Path {ends:[p,q],d,shift:0.5*self.mitre*(d[1]-d[0]).abs()};
        let (mut near,mut far) = (f64::INFINITY,f64::INFINITY);
        for l in 0..self.loops.len() {
            let n = self.loops[l].len();
            let corners = (0..n).map(|k| self.moving(l,k,d)).collect::<Option<Vec<_>>>()?;
            for k in 0..n {
                let e = &self.loops[l][k];
                let (a,b) = (&corners[k],&corners[(k+1)%n]);
                near = near.min(path.beside(e,a,b,n == 1));
                if n > 1 { near = near.min(path.from_corner(a)); }
                // no point of the segment is farther from the side than this
                let ends = [0,1].map(|i| self.moved(l,k,d[i]).map(|x| x.distance(path.ends[i])));
                let [Ok(fa),Ok(fb)] = ends else { return None };
                far = far.min(0.5*(fa+fb+length(sub(q,p)))+path.shift);
            }
        }
        let [near,far] = [near,far].map(|x| x/self.lipschitz);
        // clear of every side, it is on one side of the section throughout
        Some(if !(near > 0.) { [-far,far] } else if self.value(p,wp) < 0. { [-far,-near] } else { [near,far] })
    }

    /// Loop `l`'s corner `k` as the offset goes from `d[0]` to `d[1]`.
    fn moving(&self,l: usize,k: usize,d: [f64;2]) -> Option<Moving> {
        if let Some((c,m)) = self.corners[l][k] { return Some(Moving {at:d.map(|x| add(c,scale(m,x))),straight:true}) }
        let mid = self.corner(l,k,0.5*(d[0]+d[1])).ok()?;
        Some(Moving {at:[mid;2],straight:d[0] == d[1]})
    }

    /// Edge `piece`'s whole line or circle at depth `w`, negative on its material side.
    pub(crate) fn carrier(&self,p: P,w: f64,piece: usize) -> Option<f64> {
        let d = w.abs()*self.taper;
        let (mut l,mut k) = (0,piece);
        while k >= self.loops.get(l)?.len() { k -= self.loops[l].len(); l += 1; }
        let e = self.moved(l,k,d).unwrap_or_else(|_| self.loops[l][k].clone());
        let v = match e {
            Edge::Line {a,b,..} => -cross(unit(sub(b,a)),sub(p,a)),
            Edge::Arc {center,radius,sweep,..} => (length(sub(p,center))-radius)*sweep.signum(),
            Edge::Conic {..} => return None,
        };
        Some(v/self.lipschitz)
    }

    /// How many edges the loops have.
    pub(crate) fn pieces(&self) -> usize { self.loops.iter().map(Vec::len).sum() }

    /// A radius about the profile's origin within which every section lies.
    pub(crate) fn reach(&self) -> f64 { self.reach }
}

/// A section's corner over a segment: where it is at the segment's two ends, straight between; or,
/// `straight` not, where it is midway, no farther off anywhere than `Path::shift`.
struct Moving { at: [P;2],straight: bool }

/// A segment through a drafted prism, as its sections see it: a point of the profile's plane going
/// straight from one of `ends` to the other while the section's offset goes from `d[0]` to `d[1]`.
struct Path { ends: [P;2],d: [f64;2],
    /// How far any point of a side is, at most, from where it is midway.
    shift: f64 }

impl Path {
    fn slack(&self,c: &Moving) -> f64 { if c.straight { 0. } else { self.shift } }

    /// A number the segment is nowhere nearer a corner than.
    fn from_corner(&self,c: &Moving) -> f64 {
        // the corner's own motion taken from the point's, which leaves a segment about the origin
        let [a,b] = [0,1].map(|i| sub(self.ends[i],c.at[i]));
        let v = sub(b,a);
        let t = if dot(v,v) > 0. { (-dot(a,v)/dot(v,v)).clamp(0.,1.) } else { 0. };
        length(add(a,scale(v,t)))-self.slack(c)
    }

    /// A number the segment is nowhere nearer the inside of a side than, over the stretch of it that
    /// stands square to the side: infinite where none does. A line moves along its own normal and an
    /// arc about its own centre, so the one's distance runs straight and the other's is convex.
    fn beside(&self,e: &Edge,a: &Moving,b: &Moving,whole: bool) -> f64 {
        let mut stretch = [0.,1.];
        match *e {
            Edge::Line {a:from,b:to,..} => {
                let t = unit(sub(to,from));
                keep(&mut stretch,[0,1].map(|i| dot(sub(self.ends[i],a.at[i]),t)+self.slack(a)));
                keep(&mut stretch,[0,1].map(|i| dot(sub(b.at[i],self.ends[i]),t)+self.slack(b)));
                if stretch[0] > stretch[1] { return f64::INFINITY }
                let h = [0,1].map(|i| dot(sub(self.ends[i],from),left(t))-self.d[i]);
                let [x,y] = stretch.map(|s| h[0]+s*(h[1]-h[0]));
                if x*y <= 0. { 0. } else { x.abs().min(y.abs()) }
            }
            Edge::Arc {center,radius,sweep,..} => {
                let sg = sweep.signum();
                let [p,q] = self.ends.map(|x| sub(x,center));
                let r = self.d.map(|d| radius-d*sg);
                if !whole {
                    // the rays to its ends, each turned no further than its corner goes about the centre
                    let least = r[0].min(r[1]);
                    let (ca,cb) = (sub(mid(a.at),center),sub(mid(b.at),center));
                    let reach = length(p).max(length(q));
                    let turn = |c: &Moving| if self.slack(c) > 0. { reach*(self.slack(c)/least).min(1.)*1.6 } else { 1e-12*reach };
                    let (ua,ub) = (unit(ca),unit(cb));
                    let past = [p,q].map(|x| sg*cross(ua,x)+turn(a));
                    let short = [p,q].map(|x| sg*cross(x,ub)+turn(b));
                    // (a whole turn less a sliver is read as the whole circle)
                    let swept = (sg*cross(ua,ub).datan2(dot(ua,ub))).rem_euclid(TAU);
                    if (swept-PI).abs() < 1e-3 || self.slack(a)+self.slack(b) > 1e-3*least { }
                    else if swept < PI { keep(&mut stretch,past); keep(&mut stretch,short); }
                    else if past.iter().chain(&short).all(|&x| x < 0.) { return f64::INFINITY }
                    if stretch[0] > stretch[1] { return f64::INFINITY }
                }
                // √(h² + x²) − r along the segment: convex, `r` running straight
                let v = sub(q,p);
                let l = length(v);
                let at = |s: f64| length(add(p,scale(v,s)))-(r[0]+s*(r[1]-r[0]));
                let ends = stretch.map(at);
                let mut low = ends[0].min(ends[1]);
                let k = if l > 0. { (r[0]-r[1])/l } else { 0. };
                if l > 0. && k.abs() < 1. {
                    let u = scale(v,1./l);
                    let h = cross(u,p).abs();
                    low = low.min(at(((-h*k/(1.-k*k).sqrt()-dot(p,u))/l).clamp(stretch[0],stretch[1])));
                }
                let high = ends[0].max(ends[1]);
                if low > 0. { low } else if high < 0. { -high } else { 0. }
            }
            Edge::Conic {..} => unreachable!("refused when read"),
        }
    }
}

fn mid([a,b]: [P;2]) -> P { scale(add(a,b),0.5) }

/// The part of a stretch over which what runs straight from `f[0]` at 0 to `f[1]` at 1 is not negative.
fn keep(stretch: &mut [f64;2],f: [f64;2]) {
    if f[0] < 0. && f[1] < 0. { *stretch = [1.,0.]; return }
    let root = f[0]/(f[0]-f[1]);
    if f[0] < 0. { stretch[0] = stretch[0].max(root) } else if f[1] < 0. { stretch[1] = stretch[1].min(root) }
}
