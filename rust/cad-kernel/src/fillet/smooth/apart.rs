//! **A contact and its crease over different faces** (#948 item 4): where four faces of a side meet
//! tangent at a corner beside the crease — a housing's wall, the round of its upright edge, and
//! each one's round of the top rim — the crease (a boss's foot, drawn by the boss) may pass the
//! corner on one side and the ball's contact with the side on the other. The two then cross
//! different seams, and run over different faces: the crease up the wall and over the wall's rim
//! onto the top, the contact up the upright's round and over its rim. No seam from a vertex of the
//! crease is then where the contact changes face (`rolled_along`), nor does the contact come back
//! across the seam it left (`overrun`).
//!
//! So the contact is walked over the side's faces for itself, changing face across whichever
//! tangent seam it crosses, from the face it stands on over the crease's end — which may be another
//! than the crease's own there — to the other end. The side's strip is then what lies between the
//! two walks, in a face on each face of the side it lies over, parted by the seams between: each
//! seam followed from where the contact crosses it, or the crease does, or the cap at an end, to
//! where it leaves the strip or to a corner within it, and from the corner along every seam there.
//!
//! Built where a face cuts the crease off at both its ends, past which the contact crosses no seam,
//! and where the crease closes round a loop (a boss square out of the wall, its foot's contact alone
//! reaching round the corner): the ball is walked from over the middle of its first edge, the faces
//! it touches there, back to itself, the canal seamed there and no cap. Each side's faces no two of
//! one surface.
use crate::util::fmath::Det;
use super::*;
use crate::geom::Traced;
use std::collections::{BTreeMap,BTreeSet};

/// A tangent seam round a face: the edge, the face across it, its curve, and which way (along the
/// curve's tangent by the face's outward normal) is off the face.
struct Seam<'b> { edge: usize,into: usize,curve: &'b Curve,sign: f64 }

/// Where a side's contact crosses from one face onto another: the seam (off the face it leaves),
/// that face, and where along the canal.
struct Crossing<'b> { seam: Seam<'b>,from: usize,u: f64 }

/// The body the ball rolls on, and what of its faces no side goes on into: its ends'.
struct Sides<'b> { b: &'b Brep,by: &'b [Vec<usize>],ending: BTreeSet<usize> }

impl<'b> Sides<'b> {
    /// The tangent seams round face `f`, off it into a face that ends nothing.
    fn seams(&self,f: usize) -> Vec<Seam<'b>> {
        self.b.faces()[f].loops.iter().flatten().filter_map(|c| {
            let e = c.edge.index();
            let &[x,y] = &self.by[e][..] else { return None };
            let into = if x == f { y } else { x };
            if into == f || self.ending.contains(&into) { return None }
            let EdgeCurve::Curve(curve) = &self.b.edges()[e].curve else { return None };
            if !super::super::overrun::seam(self.b,e,f,into) { return None }
            // (a face's loops run counter-clockwise about its outward normal: off the face lies to the
            // right of the way its edge is walked)
            Some(Seam {edge:e,into,curve,sign:if c.reversed { -1. } else { 1. }})
        }).collect()
    }

    /// The parameter of `q`'s foot on edge `e`, a closed curve's the one nearest the edge's span.
    fn foot(&self,e: usize,curve: &Curve,q: V) -> f64 {
        let t = curve.inverse(q);
        let [lo,hi] = self.b.edges()[e].t;
        curve.period().map_or(t,|p| around(t,0.5*(lo+hi)-0.5*p,p))
    }

    /// How far `q` stands past `seam`, off face `f`.
    fn past(&self,f: usize,seam: &Seam,q: V) -> f64 {
        let t = self.foot(seam.edge,seam.curve,q);
        let at = seam.curve.point(t);
        let w = unit(cross(seam.curve.tangent(t),self.b.faces()[f].outward_gradient(at)));
        seam.sign*dot(sub(q,at),w)
    }

    /// Whether `q`'s foot on `seam` lies on its edge, run on by `slack` at either end.
    fn beside(&self,seam: &Seam,q: V,slack: f64) -> bool {
        let t = self.foot(seam.edge,seam.curve,q);
        let [lo,hi] = self.b.edges()[seam.edge].t;
        let give = slack/norm(seam.curve.tangent(t)).max(1e-300);
        lo-give <= t && t <= hi+give
    }

    /// How far `q` stands from the edge of `seam`: off its end where its foot on a line or an arc is past
    /// it, and of any other from its curve run on, which is no farther.
    fn off(&self,seam: &Seam,q: V) -> f64 {
        let t = self.foot(seam.edge,seam.curve,q);
        let [lo,hi] = self.b.edges()[seam.edge].t;
        let to = |t: f64| distance(q,seam.curve.point(t));
        if (t < lo || t > hi) && matches!(seam.curve,Curve::Line {..} | Curve::Circle(..)) { to(lo).min(to(hi)) } else { to(t) }
    }

    /// Whether vertex `v` stands on a face that ends the crease.
    fn at_end(&self,v: VertexId) -> bool {
        self.b.edges().iter().zip(self.by).any(|(ed,fs)| ed.v.contains(&v) && fs.iter().any(|f| self.ending.contains(f)))
    }
}

/// One end of the crease as the ball stands over it: the crease's faces there and the contact's, the
/// ball's centre, the way off the crease, and how far it rolls on at most.
struct End { own: [usize;2],on: [usize;2],vertex: u32,p: V,c: V,outward: V,most: f64 }

/// **The seams within a side's strip** (see the module): the points where the strip's boundary meets
/// each seam — the contact's crossings and the caps' — and the pieces laid so far, each by its seam
/// and its two ends, with the piece's edge.
struct Within<'s,'b> {
    sides: &'s Sides<'b>,
    met: BTreeMap<usize,Vec<(f64,VertexId)>>,
    /// The body's vertices the strip holds, the crease's among them.
    held: BTreeMap<u32,VertexId>,
    laid: BTreeMap<(usize,[VertexId;2]),usize>,
}

impl Within<'_,'_> {
    /// Edge `e`'s seam followed from `from` (at its parameter `t`) the way `dir` goes, to the next
    /// point the strip's boundary meets it at or the edge's own end, and on from a corner within the
    /// strip along every other seam there.
    fn follow(&mut self,out: &mut Editor,e: usize,t: f64,from: VertexId,dir: f64) -> Result<(),KernelError> {
        let b = self.sides.b;
        let mut left = vec![(e,t,from,dir)];
        while let Some((e,t,from,dir)) = left.pop() {
            let ed = &b.edges()[e];
            let EdgeCurve::Curve(curve) = &ed.curve else { return Err(KernelError::failed("a side goes on across a seam of no curve")) };
            let hair = 1e-9*(ed.t[1]-ed.t[0]).abs();
            let last = usize::from(dir > 0.);
            let corner = ed.v[last];
            // (a corner on the face cutting the crease off is past the strip's own end: the seam runs
            // on by its curve to the cap)
            let mut next: Option<(f64,VertexId,bool)> = (!self.sides.at_end(corner) || self.held.contains_key(&corner.raw()))
                .then(|| (ed.t[last],corner,true)).filter(|x| (x.0-t)*dir > hair);
            for &(x,v) in self.met.get(&e).into_iter().flatten() {
                if (x-t)*dir > hair && next.is_none_or(|n| (x-n.0)*dir < 0.) { next = Some((x,v,false)) }
            }
            let Some((to,v,own)) = next else {
                return Err(KernelError::failed("a seam within a round's strip runs off its end"))
            };
            let known = own.then(|| self.held.get(&v.raw()).copied()).flatten();
            let at = match (own,known) {
                (false,_) => v,
                (true,Some(k)) => k,
                (true,None) => { let k = out.copy_vertex(&b.vertices()[v.index()]); self.held.insert(v.raw(),k); k }
            };
            let key = (e,if from <= at { [from,at] } else { [at,from] });
            if self.laid.contains_key(&key) { continue }
            let piece = if dir > 0. { out.edge(EdgeCurve::Curve(curve.clone()),[t,to],[from,at]) }
                else { out.edge(EdgeCurve::Curve(curve.clone()),[to,t],[at,from]) };
            self.laid.insert(key,piece.index());
            if !own || known.is_some() { continue }
            // (a seam closing on itself comes round to where it starts, and goes on there)
            if ed.v[0] == ed.v[1] { left.push((e,ed.t[1-last],at,dir)) }
            // a corner within the strip: every edge there is a seam the side goes on across, but the
            // line a face closing round is seamed to itself along, which parts nothing
            for (g,other) in b.edges().iter().enumerate().filter(|(g,x)| *g != e && x.v.contains(&v)) {
                if self.sides.by[g].iter().all(|&f| f == self.sides.by[g][0]) { continue }
                let tangent = matches!(self.sides.by[g][..],[x,y] if x != y && super::super::overrun::seam(b,g,x,y));
                if !tangent || other.v[0] == other.v[1] {
                    return Err(KernelError::failed("a sharp edge runs into a round's strip"))
                }
                let first = usize::from(other.v[1] == v);
                left.push((g,other.t[first],at,if first == 0 { 1. } else { -1. }));
            }
        }
        Ok(())
    }
}

/// Whether `p` lies within the closed walk `outline`, in the parameters of a surface of `periods`.
fn within(outline: &[Uv],p: Uv,periods: [Option<f64>;2]) -> bool {
    let turns = periods.map(|q| q.map_or(vec![0.],|q| vec![-q,0.,q]));
    turns[0].iter().any(|du| turns[1].iter().any(|dv| {
        let (u,v) = (p[0]+du,p[1]+dv);
        let n = outline.len();
        (0..n).filter(|&i| {
            let (a,z) = (outline[i],outline[(i+1)%n]);
            (a[1] > v) != (z[1] > v) && u < a[0]+(v-a[1])/(z[1]-a[1])*(z[0]-a[0])
        }).count()%2 == 1
    }))
}

/// **A sheet closing round its first parameter, opened where no point of `pts` (on it) stands**: in the
/// middle of the widest stretch round it that holds none, the same net cut there and joined where it
/// was open (`Net::joined_u`), so that a strip over the line it is seamed along is one stretch of it.
/// `None` for any other surface, and one `pts` stand clear of the seam of as it is.
fn opened_away(s: &Surface,pts: &[V],tol: f64) -> Option<Surface> {
    let Surface::BSpline(f,net) = s else { return None };
    let ([u0,u1],n) = (net.domain()[0],net.poles.len());
    if (0..net.poles[0].len()).any(|j| distance(net.poles[0][j],net.poles[n-1][j]) > tol) { return None }
    let mut us: Vec<f64> = pts.iter().map(|&p| s.inverse(p)[0]).collect();
    us.sort_by(f64::total_cmp);
    let over = us.first()?+(u1-u0)-us.last()?;
    let (at,wide) = us.windows(2).map(|w| (0.5*(w[0]+w[1]),w[1]-w[0])).max_by(|a,b| a.1.total_cmp(&b.1))?;
    if over >= wide { return None }
    let v = net.domain()[1];
    Some(Surface::BSpline(*f,Arc::new(net.segment([at,u1],v).joined_u(&net.segment([u0,at],v),tol)?)))
}

/// `es` (edges of `b`) in the loops they close: every vertex of them on two — or, where the crease
/// touches a seam, on two of the crease's (`run`) and two of the seam's, each going on into its own.
fn loops_of(b: &Brep,es: &BTreeSet<usize>,run: &BTreeSet<usize>) -> Result<Vec<Vec<usize>>,KernelError> {
    let mut at: BTreeMap<VertexId,Vec<usize>> = BTreeMap::new();
    for &e in es { for v in b.edges()[e].v { at.entry(v).or_default().push(e) } }
    // the edges `e` goes on into at `v`
    let on = |v: VertexId,e: usize| -> Vec<usize> {
        let all = &at[&v];
        let own: Vec<usize> = all.iter().copied().filter(|g| run.contains(g) == run.contains(&e)).collect();
        if all.len() == 4 && own.len() == 2 { own } else { all.clone() }
    };
    if es.iter().any(|&e| b.edges()[e].v.iter().any(|&v| on(v,e).len() != 2)) {
        return Err(KernelError::failed("a round's strip on a face closes in no loop"))
    }
    let (mut left,mut out) = (es.clone(),Vec::new());
    while let Some(e) = left.pop_first() {
        let mut l = vec![e];
        let mut i = 0;
        while i < l.len() {
            for v in b.edges()[l[i]].v { for g in on(v,l[i]) { if left.remove(&g) { l.push(g) } } }
            i += 1;
        }
        out.push(l);
    }
    Ok(out)
}

/// The faces the ball touches from `on` and `c`, over the crease: across each seam a contact stands
/// past, until it stands on the faces it touches; and its centre on their offsets.
fn settled(ball: &Ball,sides: &Sides,mut on: [usize;2],mut c: V) -> Result<([usize;2],V),KernelError> {
    let (r,tol) = (ball.r,ball.tol);
    for _ in 0..8 {
        let [oa,ob] = [ball.offset(on[0])?,ball.offset(on[1])?];
        c = Traced::new(oa.clone(),ob.clone(),Vec::new(),false).project(c);
        let x = ball.contacts(&oa,&ob,on,c);
        let next = (0..2).find_map(|k| sides.seams(on[k]).into_iter()
            .find(|s| sides.past(on[k],s,x[k]) > 10.*tol && sides.beside(s,x[k],r)
                && distance(x[k],s.curve.point(s.curve.inverse(x[k]))) < 2.*r)
            .map(|s| (k,s.into)));
        let Some((k,g)) = next else { return Ok((on,c)) };
        on[k] = g;
    }
    Err(KernelError::failed(format!("the ball of {} settles on no face over its crease's end",ball.names)))
}

/// Where the ball stands over the middle of `link` of a closed crease (`over_link`).
fn over_middle(ball: &Ball,sides: &Sides,link: &Link) -> Result<([usize;2],V,V),KernelError> { over_link(ball,sides,link,0.5) }

/// Where the ball stands over `link` of a crease at `s` of its edge, and the way along it there: the
/// faces it touches, its centre and the way.
fn over_link(ball: &Ball,sides: &Sides,link: &Link,s: f64) -> Result<([usize;2],V,V),KernelError> {
    let ed = &ball.b.edges()[link.edge];
    let EdgeCurve::Curve(cv) = &ed.curve else { return Err(KernelError::failed(format!("{} meet at a point",ball.names))) };
    let t = ed.t[0]+(ed.t[1]-ed.t[0])*s;
    let p = cv.point(t);
    let o = [ball.offset(link.faces[0])?,ball.offset(link.faces[1])?];
    let ways = [0,1].map(|k| scale(ball.toward(&o[k],link.faces[k],p),-1.));
    let (on,c) = settled(ball,sides,link.faces,across(p,ways,ball.r))?;
    Ok((on,c,scale(unit(cv.tangent(t)),if link.back { -1. } else { 1. })))
}

/// **What cuts `crease` off at each end** (as `rolled_along` cuts one off), and where the ball stands
/// over it: from the crease's own two faces across each seam a contact stands past, until it stands
/// on the faces it touches.
fn ends_of<'b>(m: &'b Meeting<'b>,ball: &Ball<'b>,crease: &Crease,chain: &[usize]) -> Result<(Vec<Trim>,[End;2],Sides<'b>),KernelError> {
    let (b,names,r,tol) = (ball.b,ball.names,ball.r,ball.tol);
    let mut trims: Vec<Trim> = Vec::new();
    let mut ending: BTreeSet<usize> = BTreeSet::new();
    let mut end_of = |j: usize| -> Result<End,KernelError> {
        let link = if j == 0 { &crease.links[0] } else { crease.links.last().unwrap() };
        let (own,vertex) = (link.faces,crease.ends[j]);
        let p = b.vertices()[vertex as usize].p;
        let [oa,ob] = [ball.offset(own[0])?,ball.offset(own[1])?];
        let e = [ball.toward(&oa,own[0],p),ball.toward(&ob,own[1],p)];
        let ways = e.map(|e| scale(e,-1.));
        let section = |_: usize,_: usize,_: V| -> Result<Cut,KernelError> {
            Err(KernelError::failed(format!("the fillet of {names} is cut off where a side goes on tangent, which is not built yet")))
        };
        let (trim,faces) = end_at(b,&m.by,&crease.side_faces,chain,vertex,ways,tol,names,r,true,ball.concave,&section,None)?;
        ending.extend(faces);
        let c = Traced::new(oa,ob,Vec::new(),false).project(across(p,ways,r));
        let along = unit(cross(e[0],e[1]));
        let most = trim.cuts.iter().map(|x| x.beyond(trim.o,along,r)).fold(0.,f64::max);
        let off = way_at(b,link,j == 1,names)?;
        trims.push(trim);
        Ok(End {own,on:own,vertex,p,c,outward:if j == 0 { scale(off,-1.) } else { off },most})
    };
    let mut ends = [end_of(0)?,end_of(1)?];
    let sides = Sides {b,by:&m.by,ending};
    for end in &mut ends { (end.on,end.c) = settled(ball,&sides,end.on,end.c)?; }
    Ok((trims,ends,sides))
}

/// **Whether the ball stands on another face than its crease's own over an end of `crease`**, one a
/// face cuts off at both ends, or over the middle of an edge of one that closes: rolled on the crease's own there, it rolls on a surface run on past the
/// face, and takes what no ball does.
pub(super) fn parted(b: &Brep,m: &Meeting,crease: &Crease,r: f64,tol: f64) -> bool {
    let ball = Ball::new(b,&m.names,m.concave,r,tol);
    let chain: Vec<usize> = crease.links.iter().map(|l| l.edge).collect();
    if crease.closed {
        let sides = Sides {b,by:&m.by,ending:BTreeSet::new()};
        // (a piece of the surface of one of theirs is no other face to the ball)
        return crease.links.iter().any(|l| over_middle(&ball,&sides,l).is_ok_and(|(on,..)|
            (0..2).any(|k| on[k] != l.faces[k] && !super::super::one_surface(b,on[k],l.faces[k],tol))))
    }
    ends_of(m,&ball,crease,&chain).is_ok_and(|(_,ends,_)| ends.iter().any(|e| e.on != e.own))
}

/// **What cuts `crease` off lower than its ball, no section of the ball clear of it** (#1886): a rib's
/// end all but flush with the barrel it stands on. Rolled on past the vertex for its section to clear
/// the end face, the ball goes round over that face and comes back through it, never clear of it as far
/// as it is rolled; or the crease comes to the face along it. Neither way is the run cut off there,
/// whatever its seams are asked. Said by the end face, and how far it stands off the side it stands on,
/// where the ball in the corner of those two would touch it farther off than any of its edges reaches: a
/// taller one is not what is in the ball's way, nor is one whose ball goes on across a seam before it
/// comes back. None for any other crease, and for one no face cuts off at its other end.
pub(in crate::fillet) fn turned_back(b: &Brep,m: &Meeting,crease: &Crease,r: f64,tol: f64) -> Option<KernelError> {
    if !m.concave || crease.closed || crease.cut != [true,true] { return None }
    let ball = Ball::new(b,&m.names,m.concave,r,tol);
    (0..2).find_map(|j| {
        let link = if j == 0 { &crease.links[0] } else { crease.links.last().unwrap() };
        let vertex = crease.ends[j];
        let p = b.vertices()[vertex as usize].p;
        // the end face, standing on one of the crease's two sides: `f` on `g`, their edge at the vertex
        let (f,g) = super::others_at(b,&m.by,&link.faces,vertex).into_iter().find_map(|f| {
            let on = |&g: &usize| b.edges().iter().enumerate().any(|(e,ed)| ed.v.contains(&VertexId(vertex))
                && m.by[e].contains(&f) && m.by[e].contains(&g) && super::super::fold(b,e,p,f,g).is_some_and(|x| x > 1e-6));
            link.faces.iter().find(|g| on(g)).map(|&g| (f,g))
        })?;
        let side = &b.faces()[g].surface;
        // how far its edges reach off that side, and how far off the ball in their corner touches it
        let reaches = b.faces()[f].loops.iter().flatten().filter_map(|c| {
            let ed = &b.edges()[c.edge.index()];
            if matches!(ed.curve,EdgeCurve::Degenerate) { return None }
            let at = |i: usize| ed.point(ed.t[0]+(ed.t[1]-ed.t[0])*i as f64/64.,b.vertices());
            (0..=64).map(|i| side.implicit(at(i)).abs()).reduce(f64::max)
        }).fold(0.,f64::max);
        let out = |f: usize| unit(b.faces()[f].outward_gradient(p));
        let corner = across(p,[out(f),out(g)],r);
        let touched = side.implicit(sub(corner,scale(out(f),r))).abs();
        if reaches >= touched-10.*tol { return None }
        // (as `cut_by` reads a face the run meets along it, which cuts nothing off)
        let along = dot(way_at(b,link,j == 1,&m.names).ok()?,out(f)).abs() < super::super::MIN_TURN.dsin();
        if !along && !comes_back(b,m,&ball,crease,j,f) { return None }
        let [face,other] = [f,g].map(|f| b.faces()[f].name.joined());
        let figure = |x: f64| crate::util::json::fmt_g(x,3);
        let how = if along { "its crease comes there along" } else { "it turns back over" };
        Some(KernelError::failed(format!("the ball of {}, of radius {}, cannot roll on past where `{face}` cuts its run off at \
            {p:.4?}: {how} `{face}`, which stands no more than {}mm off `{other}`, where a ball of that radius touches it {}mm \
            off. Make `{face}` reach past the ball's touch, or carry it on into the body under `{other}`, or round the edge \
            smaller than `{face}` reaches",m.names,crate::util::json::fmt_g(r,6),figure(reaches),figure(touched)))
            .at(Witness::Point(p)).of(About::Face(f)).during(super::super::PAST_END))
    })
}

/// Whether the ball rolled on past end `j` of `crease`, as far as it is rolled for its section to clear
/// what cuts it off there, goes past the end face `f` and comes back onto the side kept, no section
/// clear and no seam crossed before it does.
fn comes_back(b: &Brep,m: &Meeting,ball: &Ball,crease: &Crease,j: usize,f: usize) -> bool {
    let chain: Vec<usize> = crease.links.iter().map(|l| l.edge).collect();
    let Ok((trims,ends,sides)) = ends_of(m,ball,crease,&chain) else { return false };
    let (r,trim,end) = (ball.r,&trims[j],&ends[j]);
    let Ok((oa,ob,_,curve,t0,dir)) = ball.meeting_at(end.on,end.c,end.outward,4.*r+end.most) else { return false };
    let x = |t: f64| ball.contacts(&oa,&ob,end.on,curve.point(t));
    let round = end.on.map(|f| sides.seams(f));
    let ahead = |t: f64| -> Vec<bool> { let x = x(t); (0..2).flat_map(|k| round[k].iter().map(move |s| (k,s)))
        .map(|(k,s)| sides.past(end.on[k],s,x[k]) > 0. && sides.beside(s,x[k],0.)).collect() };
    // how far its centre stands within every cut there, and past the end face
    let kept = |t: f64| trim.cuts.iter().map(|c| c.kept(curve.point(t))).fold(f64::INFINITY,f64::min);
    let beyond = |t: f64| { let e = &b.faces()[f]; let d = e.surface.implicit(curve.point(t)); if e.reversed { -d } else { d } };
    let (mut t,mut on,mut gone) = (t0,0.,false);
    let before = ahead(t0);
    while on < end.most {
        if ball.past(trim,curve.point(t),x(t)) || ahead(t).iter().zip(&before).any(|(now,then)| *now && !then) { return false }
        gone |= beyond(t) > 0.1*r;
        if gone && kept(t) > 0.1*r { return true }
        t += dir*(r/16.)/norm(curve.tangent(t)).max(1e-300);
        on += r/16.;
    }
    false
}

/// **Whether the ball over vertex `v` of a run stands on a face that is not there** (#948): `c` its
/// centre there against the run's own two faces, `on`. Where a side goes on tangent into another face
/// at `v` its contact may stand in their seam's line and past the seam's end, on a face beyond both,
/// so no section there joins the run to the next (`carried`). A piece of a surface of theirs (a
/// plate's top a union left in two) is no other face to the ball.
pub(super) fn beyond(b: &Brep,m: &Meeting,on: [usize;2],v: u32,c: V,r: f64,tol: f64) -> bool {
    let ball = Ball::new(b,&m.names,m.concave,r,tol);
    let sides = Sides {b,by:&m.by,ending:BTreeSet::new()};
    let there = others_at(b,&m.by,&[],v);
    settled(&ball,&sides,on,c).is_ok_and(|(faces,_)| faces.iter()
        .any(|&f| !there.iter().any(|&g| g == f || super::super::one_surface(b,g,f,tol))))
}

/// Whether the ball rolled round `crease`, one closing on itself, stands on another face than the
/// crease's own anywhere, read every 256th of each of its edges.
pub(super) fn leaves(b: &Brep,m: &Meeting,crease: &Crease,r: f64,tol: f64) -> bool {
    let ball = Ball::new(b,&m.names,m.concave,r,tol);
    let sides = Sides {b,by:&m.by,ending:BTreeSet::new()};
    crease.links.iter().any(|l| (0..256).any(|i| over_link(&ball,&sides,l,i as f64/256.).is_ok_and(|(on,..)| on != l.faces)))
}

/// How many places over an edge `elsewhere` stands the ball at before it says nothing.
const STOOD: usize = 64;

/// **Whether a contact of the ball rolled round `crease`, one closing on itself, goes round on a face
/// of another surface than any the crease runs beside there, across no seam**: what `roll` refuses
/// once it has walked the ball (`strange`), and `rolled_along`, whose contact is on the crease's own
/// faces, for the body it leaves. Read at places round the crease, halved between until how far the
/// face's seams stand off the contact runs evenly from one to the next, at a hundredth of the walk,
/// which traces the meeting of the faces' offsets and fits it. False where it is not told.
pub(in crate::fillet) fn elsewhere(b: &Brep,m: &Meeting,crease: &Crease,r: f64,tol: f64) -> bool {
    if !crease.closed { return false }
    let ball = Ball::new(b,&m.names,m.concave,r,tol);
    let sides = Sides {b,by:&m.by,ending:BTreeSet::new()};
    let Ok((on,..)) = over_middle(&ball,&sides,&crease.links[0]) else { return false };
    (0..2).any(|k| {
        let f = on[k];
        if !crease.changes[k].is_empty() || crease.links.iter().any(|l| super::super::one_surface(b,l.faces[k],f,tol)) { return false }
        let seams = sides.seams(f);
        // (how far the seams round the face stand from the contact over `link`, on that face)
        let off = |link: &Link,s: f64| -> Option<f64> {
            let (on,c,_) = over_link(&ball,&sides,link,s).ok()?;
            if on[k] != f { return None }
            let [oa,ob] = [ball.offset(on[0]).ok()?,ball.offset(on[1]).ok()?];
            let q = ball.contacts(&oa,&ob,on,c)[k];
            Some(seams.iter().map(|s| sides.off(s,q)).fold(f64::INFINITY,f64::min))
        };
        crease.links.iter().all(|link| {
            let at: Option<Vec<f64>> = (0..=4).map(|i| off(link,i as f64/4.)).collect();
            let Some(at) = at else { return false };
            let mut left: Vec<([f64;2],[f64;2])> = (0..4).map(|i| ([i as f64/4.,(i+1) as f64/4.],[at[i],at[i+1]])).collect();
            let mut stood = 0;
            while let Some(([s,t],[a,z])) = left.pop() {
                stood += 1;
                let mid = 0.5*(s+t);
                let Some(x) = off(link,mid).filter(|_| stood <= STOOD) else { return false };
                if (x-0.5*(a+z)).abs() <= 0.25*a.min(z).min(x) { continue }
                left.extend([([s,mid],[a,x]),([mid,t],[x,z])]);
            }
            true
        })
    })
}

/// The ball of radius `r` rolled along `crease`, its contacts walked over each side's faces apart
/// from it (see the module).
pub(super) fn roll(b: &Brep,m: &Meeting,crease: &Crease,r: f64,tol: f64) -> Result<Rolled,KernelError> {
    let names = &m.names;
    let failed = |said: &str| KernelError::failed(format!("the fillet of {names}: {said}"));
    let concave = m.concave;
    let closed = crease.closed;
    if !(closed || crease.cut == [true,true]) || !closed && crease.alike.iter().any(|a| !a.is_empty()) {
        return Err(failed("its contact and its crease run over different faces, built only where a face cuts it off at each end \
            or it closes on itself"))
    }
    // (each edge of the crease on the piece of a side's surface it is an edge of, which the crease
    // names by the first it came on: a side is walked here over its faces as they are)
    let mut crease = crease.clone();
    for l in &mut crease.links {
        for k in 0..2 {
            if let Some(&f) = crease.alike[k].iter().find(|&f| m.by[l.edge].contains(f)) { l.faces[k] = f }
        }
    }
    let crease = &crease;
    let ball = Ball::new(b,names,concave,r,tol);
    let chain: Vec<usize> = crease.links.iter().map(|l| l.edge).collect();
    let size = b.size();
    let (trims,ends,sides) = if closed { (Vec::new(),Vec::new(),Sides {b,by:&m.by,ending:BTreeSet::new()}) } else {
        let (trims,ends,sides) = ends_of(m,&ball,crease,&chain)?;
        (trims,Vec::from(ends),sides)
    };
    let grow = 4.*r+ends.iter().map(|e| e.most).fold(0.,f64::max);
    // the ball where it starts, the way it goes on, and where it is done: round a loop, back there
    let (first,last) = match &ends[..] {
        [a,z] => ((a.on,a.c,scale(a.outward,-1.)),(z.on,z.c)),
        _ => { let at = over_middle(&ball,&sides,&crease.links[0])?; (at,(at.0,at.1)) }
    };
    let step = r/16.;
    // **a step of the ball from `t` to `t1` along `curve`**: the first seam a contact of `faces`
    // crosses between them
    let crossed = |curve: &Curve,[t,t1]: [f64;2],faces: [usize;2],x: &dyn Fn(f64) -> [V;2],round: [&[Seam];2]| -> Option<(f64,usize,usize)> {
        let hair = 1e-9*(1.+norm(curve.point(t)));
        let mut first: Option<(f64,usize,usize)> = None;
        for k in 0..2 {
            for (i,s) in round[k].iter().enumerate() {
                let g = |t: f64| sides.past(faces[k],s,x(t)[k]);
                let (g0,g1) = (g(t),g(t1));
                if g0 > hair || g1 <= hair { continue }
                let root = if g0 < 0. { crate::util::roots::bracketed_root(|t| Some(g(t)),t,g0,t1,g1,1e-15*(1.+t.abs())) } else { t };
                // (across the seam's own edge, not its curve run on)
                let q = x(root)[k];
                if !sides.beside(s,q,hair) || distance(q,s.curve.point(s.curve.inverse(q))) > 0.1*r { continue }
                if first.is_none_or(|f| (root-t).abs() < (f.0-t).abs()) { first = Some((root,k,i)) }
            }
        }
        first
    };
    // **rolled on past an end** from `t`, the way `dir` goes, until its whole section lies past the cut;
    // refused where it comes back first (`Ball::comes_back`)
    let rolled_past = |j: usize,met: &Met,t: f64,dir: f64,faces: [usize;2]| -> Result<(f64,f64),KernelError> {
        let (oa,ob,_,curve,..) = met;
        let x = |t: f64| ball.contacts(oa,ob,faces,curve.point(t));
        let round = [sides.seams(faces[0]),sides.seams(faces[1])];
        let (mut t,mut on,mut gone) = (t,0.,false);
        while on < ends[j].most && !ball.past(&trims[j],curve.point(t),x(t)) {
            ball.comes_back(&trims[j],curve.point(t),&mut gone)?;
            let t1 = t+dir*step/norm(curve.tangent(t)).max(1e-300);
            if crossed(curve,[t,t1],faces,&x,[&round[0],&round[1]]).is_some() {
                return Err(failed("its contact crosses a seam past an end a face cuts it off at"))
            }
            t = t1;
            on += step;
        }
        Ok((t,on))
    };
    // **the ball's stretches**, one for each pair of faces it touches, from the first end to the last
    let mut stretches: Vec<Stretch> = Vec::new();
    let mut switched: Vec<(usize,usize,Seam)> = Vec::new();
    let mut ran_on = [0.;2];
    let (mut faces,mut c,mut way) = first;
    let mut left = (64.*size/step) as usize;
    loop {
        let met = ball.meeting_at(faces,c,way,grow)?;
        let (oa,ob,onto,curve,t0,dir) = &met;
        let (t0,dir) = (*t0,*dir);
        let x = |t: f64| ball.contacts(oa,ob,faces,curve.point(t));
        let from = if stretches.is_empty() && !closed {
            let (t,on) = rolled_past(0,&met,t0,-dir,faces)?;
            ran_on[0] = on;
            t
        } else { t0 };
        let mut round = [sides.seams(faces[0]),sides.seams(faces[1])];
        let starting = closed && stretches.is_empty();
        let (last_on,last) = last;
        let over_end = |t: f64,t1: f64| -> Option<f64> {
            // (round a loop, not where it sets out)
            if faces != last_on || starting && t == t0 { return None }
            let te = curve.inverse(last);
            let te = curve.period().map_or(te,|p| around(te,t-0.5*p,p));
            ((te-t)*dir >= 0. && (te-t1)*dir <= 0. && distance(curve.point(te),last) <= (1e3*tol).max(1e-9*(1.+norm(last)))).then_some(te)
        };
        let mut t = t0;
        let (to,switch) = loop {
            if left == 0 { return Err(failed("the ball rolls on and never reaches its run's end")) }
            left -= 1;
            let t1 = t+dir*step/norm(curve.tangent(t)).max(1e-300);
            let end = over_end(t,t1);
            let hit = crossed(curve,[t,t1],faces,&x,[&round[0],&round[1]]);
            match (end,hit) {
                (Some(te),h) if h.is_none_or(|h| (h.0-te)*dir > 0.) => {
                    if closed { break (te,None) }
                    let (t,on) = rolled_past(1,&met,te,dir,faces)?;
                    ran_on[1] = on;
                    break (t,None)
                }
                (_,Some((root,k,i))) => break (root,Some((k,i))),
                _ => t = t1,
            }
        };
        let guide = guide_of(curve,[from,to])?;
        (c,way) = (curve.point(to),scale(unit(curve.tangent(to)),dir));
        stretches.push(Stretch {faces,onto:onto.clone(),curve:curve.clone(),t:[from,to],guide});
        let Some((k,i)) = switch else { break };
        let seam = round[k].swap_remove(i);
        let left_face = std::mem::replace(&mut faces[k],seam.into);
        switched.push((k,left_face,seam));
    }
    // **round a loop, a contact all on a face the crease runs beside nowhere**: the seams between the
    // two are crossed by neither, and none is laid but from where one crosses it, so its strip there
    // would be bounded by the contact alone (a roof's underside narrower than the ball's touch all
    // round, its contact on the round of the eaves)
    let apart = |k: usize| !switched.iter().any(|s| s.0 == k) && crease.changes[k].is_empty()
        && !crease.links.iter().any(|l| l.faces[k] == last.0[k]);
    if closed && (0..2).any(apart) {
        return Err(failed("its contact goes round on another face than its crease, across no seam between them"))
    }
    let bounds = shares(&stretches);
    let frames = std::cell::RefCell::new(BTreeMap::<u64,(V,[V;2])>::new());
    let frame_at = |u: f64| -> (V,[V;2]) {
        let u = u.clamp(0.,1.);
        *frames.borrow_mut().entry(u.to_bits()).or_insert_with(|| {
            let (i,s) = share_at(&bounds,u);
            let st = &stretches[i];
            let c = if closed && (u == 0. || u == 1.) { last.1 } else { st.centre(s) };
            (c,[ball.toward(&st.onto.a,st.faces[0],c),ball.toward(&st.onto.b,st.faces[1],c)])
        })
    };
    let reach = corner_reach_over(&frame_at,&|_| r,names,0..=256)?;
    let bar = tol.max(1e-7*size);
    let Canal {net,err:net_err,spine,spine_err,contacts} = canal_fitted(&|u| { let (c,e) = frame_at(u); (c,e,r) },tol,size,
        &bounds[1..bounds.len()-1]).ok_or_else(|| failed("the canal could not be fitted"))?;
    if net_err > bar { return Err(failed(&format!("the canal misses its fit by {net_err:e}"))) }
    if spine_err > bar { return Err(failed(&format!("the spine misses its fit by {spine_err:e}"))) }
    // **the piece**: the canal, a cap in its section at each end, and each side's strip between
    let [[u0,u1],[v0,v1]] = net.domain();
    let at_u = |u: f64| u0+(u1-u0)*u;
    let at_v = [v0,v1];
    let mut out = Brep::editor();
    let (copied,run) = copy_run(b,&chain,&mut out);
    let mut worst = net_err;
    // each side's strip on each face: its edges
    let mut strips: [BTreeMap<usize,BTreeSet<usize>>;2] = [BTreeMap::new(),BTreeMap::new()];
    for (l,&e) in crease.links.iter().zip(&run) {
        for k in 0..2 { strips[k].entry(l.faces[k]).or_default().insert(e); }
    }
    let mut corners = [[VertexId(0);2];2];
    let mut arcs = [EdgeId(0);2];
    // where a cap crosses a seam between the contact's face and the crease's: the side, the seam, its
    // parameter there, the vertex and the way along the seam into the strip
    let mut capped: Vec<(usize,usize,f64,VertexId,f64)> = Vec::new();
    // round a loop, the canal's seam where it starts and ends, each contact's one vertex on it
    if closed {
        let cv = at_v.map(|v| out.vertex(net.point(u0,v)));
        corners = [cv;2];
        arcs = [out.edge(EdgeCurve::Curve(super::super::row(&net,0)),at_v,cv);2];
    }
    for (j,end) in ends.iter().enumerate() {
        let u = [0.,1.][j];
        let (c,e) = frame_at(u);
        let cv = at_v.map(|v| out.vertex(net.point(at_u(u),v)));
        corners[j] = cv;
        arcs[j] = out.edge(EdgeCurve::Curve(super::super::row(&net,[0,net.poles.len()-1][j])),at_v,cv);
        let n = unit(cross(e[0],e[1]));
        let n = if dot(n,sub(frame_at([1./64.,63./64.][j]).0,c)) > 0. { scale(n,-1.) } else { n };
        // the crease carried on past its vertex to the cap, on its own two faces
        let on: Vec<V> = (0..=8).flat_map(|i| at_v.map(|v| net.point(at_u((u-i as f64/128.).abs()),v)))
            .chain([end.p,across(c,e,r)]).collect();
        let carry = |f: usize| { let s = &b.faces()[f].surface; match s {
            Surface::Extrusion(..) => super::super::carried_on(s,&on),
            _ => super::super::run_on_past(s,&on,false).unwrap_or_else(|| reframed(s,&on)),
        } };
        let own = end.own.map(carry);
        let meeting = Traced::new(own[0].clone(),own[1].clone(),Vec::new(),false);
        let tip = super::super::crossing_plane(&meeting,c,n,across(c,e,r));
        let tip_v = out.vertex(tip);
        let mut laid = |out: &mut Editor,on: &Traced,p: V,q: V,v: [VertexId;2]| -> Result<usize,KernelError> {
            let (curve,err) = super::super::fitted(on,p,q,&|s| crate::util::space::lerp(p,q,s),tol)?;
            worst = worst.max(err);
            Ok(out.edge(EdgeCurve::Curve(curve),[0.,1.],v).index())
        };
        let ext = laid(&mut out,&meeting,tip,end.p,[tip_v,copied[&end.vertex]])?;
        for k in 0..2 { strips[k].entry(end.own[k]).or_default().insert(ext); }
        let plane = Surface::Plane(Frame::about(c,n));
        let mut cap = vec![arcs[j].index()];
        for k in 0..2 {
            let mut q = (out.vertices()[cv[k].index()].p,cv[k]);
            if end.on[k] != end.own[k] {
                // the seam from the contact's face to the crease's, run on by its curve to the cap
                let seams: Vec<Seam> = sides.seams(end.on[k]).into_iter().filter(|s| s.into == end.own[k]
                    && b.edges()[s.edge].v.iter().any(|&v| sides.at_end(v))).collect();
                let [s] = &seams[..] else { return Err(failed("no one seam parts its contact's face from its crease's at an end")) };
                if !matches!(s.curve,Curve::Line {..} | Curve::Circle(..) | Curve::Ellipse(..)) {
                    return Err(failed("the seam beside its end is not carried on past it"))
                }
                let ed = &b.edges()[s.edge];
                let at = usize::from(!sides.at_end(ed.v[0]));
                let mut t = ed.t[at];
                for _ in 0..64 {
                    let next = t+dot(sub(c,s.curve.point(t)),n)/dot(s.curve.tangent(t),n);
                    let moved = (next-t).abs();
                    t = next;
                    if moved <= 1e-15*(1.+t.abs()) { break }
                }
                let p = s.curve.point(t);
                if !(distance(p,ed.point(ed.t[at],b.vertices())) <= grow && dot(sub(p,c),n).abs() <= tol) {
                    return Err(failed("the seam beside its end meets no cap"))
                }
                let v = out.vertex(p);
                let on = Traced::new(carry(end.on[k]),plane.clone(),Vec::new(),false);
                let piece = laid(&mut out,&on,q.0,p,[q.1,v])?;
                strips[k].entry(end.on[k]).or_default().insert(piece);
                cap.push(piece);
                capped.push((k,s.edge,t,v,if dot(s.curve.tangent(t),n) > 0. { -1. } else { 1. }));
                q = (p,v);
            }
            let on = Traced::new(own[k].clone(),plane.clone(),Vec::new(),false);
            let piece = laid(&mut out,&on,q.0,tip,[q.1,tip_v])?;
            strips[k].entry(end.own[k]).or_default().insert(piece);
            cap.push(piece);
        }
        super::super::face_out(&mut out,plane,n,&cap,["start","end"][j])?;
    }
    // **each side's contact**, in a piece on each face it crosses, and the seams within the strip
    let mut contact_edges: [Vec<(EdgeId,[f64;2])>;2] = [Vec::new(),Vec::new()];
    let mut touched: [Vec<(usize,[f64;2])>;2] = [Vec::new(),Vec::new()];
    let mut crossings: [Vec<Crossing>;2] = [Vec::new(),Vec::new()];
    for (i,(k,from,seam)) in switched.into_iter().enumerate() {
        // (read again on the fitted contact, a hair off the ball's own, as `rolled_along` reads it)
        let on = |u: f64| sides.past(from,&seam,net.point(at_u(u),at_v[k]));
        let (u,near) = (bounds[i+1],1e-4);
        let u = match (on(u-near),on(u+near)) {
            (a,z) if a*z < 0. => crate::util::roots::bracketed_root(|x| Some(on(x)),u-near,a,u+near,z,1e-15),
            _ => u,
        };
        crossings[k].push(Crossing {seam,from,u:at_u(u)});
    }
    for k in 0..2 {
        let column = super::super::column(&net,[0,net.poles[0].len()-1][k]);
        let mut within = Within {sides:&sides,met:BTreeMap::new(),held:copied.clone(),laid:BTreeMap::new()};
        let mut starts: Vec<(usize,f64,VertexId,f64)> = Vec::new();
        for &(_,e,t,v,dir) in capped.iter().filter(|x| x.0 == k) {
            within.met.entry(e).or_default().push((t,v));
            starts.push((e,t,v,dir));
        }
        let mut prev = (corners[0][k],at_u(0.));
        let mut piece = |out: &mut Editor,prev: (VertexId,f64),to: (VertexId,f64),f: usize| {
            let e = out.edge(EdgeCurve::Curve(column.clone()),[prev.1,to.1],[prev.0,to.0]);
            contact_edges[k].push((e,[prev.1,to.1]));
            touched[k].push((f,[prev.1,to.1]));
            strips[k].entry(f).or_default().insert(e.index());
        };
        for x in &crossings[k] {
            let q = net.point(x.u,at_v[k]);
            let v = out.vertex(q);
            piece(&mut out,prev,(v,x.u),x.from);
            prev = (v,x.u);
            // into the strip: along the seam to the side of the contact the corner lies on
            let t = sides.foot(x.seam.edge,x.seam.curve,q);
            let (c,e) = frame_at((x.u-u0)/(u1-u0));
            let (along,toward) = (unit(column.tangent(x.u)),sub(across(c,e,r),q));
            let toward = sub(toward,scale(along,dot(toward,along)));
            within.met.entry(x.seam.edge).or_default().push((t,v));
            starts.push((x.seam.edge,t,v,if dot(x.seam.curve.tangent(t),toward) > 0. { 1. } else { -1. }));
        }
        // (a ring round its surface is seamed along an iso line of it: the contact's vertex there)
        if closed && crossings[k].is_empty() && crease.side_faces[k].len() == 1 {
            let at = b.vertices()[b.edges()[crease.links[0].edge].v[0].index()].p;
            if let Some(x) = iso_crossing(&b.faces()[last.0[k]].surface,at,&|x| net.point(at_u(x),at_v[k])) {
                let v = out.vertex(net.point(at_u(x),at_v[k]));
                piece(&mut out,prev,(v,at_u(x)),last.0[k]);
                prev = (v,at_u(x));
            }
        }
        piece(&mut out,prev,(corners[1][k],at_u(1.)),last.0[k]);
        for change in &crease.changes[k] {
            let ed = &b.edges()[change.seam];
            let first = usize::from(ed.v[1] == VertexId(change.vertex));
            starts.push((change.seam,ed.t[first],copied[&change.vertex],if first == 0 { 1. } else { -1. }));
        }
        for (e,t,v,dir) in starts { within.follow(&mut out,e,t,v,dir)? }
        for (&(e,_),&piece) in &within.laid {
            for &f in &m.by[e] { strips[k].entry(f).or_default().insert(piece); }
        }
    }
    super::super::surface_face_of(&mut out,&net,[&contact_edges[0],&contact_edges[1]],arcs,None);
    let of_crease: BTreeSet<usize> = run.iter().map(|&e| usize::from(e)).collect();
    for (k,strip) in strips.iter().enumerate() {
        for (&f,es) in strip {
            let reversed = b.faces()[f].reversed != concave;
            // round a loop, a side of one face is a ring: between the crease and the contact
            if closed && strip.len() == 1 {
                let crease: Vec<usize> = run.iter().map(|&e| usize::from(e)).collect();
                let walk: Vec<usize> = contact_edges[k].iter().map(|&(e,_)| e.index()).collect();
                super::super::strip(&mut out,&walk,&crease,&b.faces()[f].surface.clone(),reversed,["a","b"][k])?;
                continue
            }
            let mut found: Vec<(Surface,Loop)> = Vec::new();
            for es in loops_of(out.as_brep(),es,&of_crease)? {
                let pts: Vec<V> = es.iter().flat_map(|&e| { let ed = &out.edges()[e];
                    (0..8).map(|i| ed.point(ed.t[0]+(ed.t[1]-ed.t[0])*i as f64/8.,out.vertices())).collect::<Vec<V>>() }).collect();
                let own = &b.faces()[f].surface;
                let surface = match own {
                    Surface::Extrusion(..) => super::super::carried_on(own,&pts),
                    _ => opened_away(own,&pts,tol).or_else(|| super::super::run_on_past(own,&pts,false))
                        .unwrap_or_else(|| reframed(own,&pts)),
                };
                let l = closed_loop(out.as_brep(),&es,&surface)?;
                let turns = surface.periods().iter().zip(l.turn).any(|(p,t)| p.is_some_and(|p| (t/p).round() != 0.));
                if turns { return Err(failed("a side of several faces winds round one of them")) }
                found.push((surface,l));
            }
            // the loops the largest first, each a face's outline or a hole in one that holds it
            found.sort_by(|x,y| y.1.area.abs().total_cmp(&x.1.area.abs()));
            let mut faces: Vec<(Surface,Vec<Uv>,Vec<Vec<Coedge>>)> = Vec::new();
            for (surface,l) in found {
                // (by its point farthest off the other: the two may touch at one, where a crease touches a seam)
                let off = |outline: &[Uv],p: Uv| outline.iter().map(|q| (p[0]-q[0]).dhypot(p[1]-q[1])).fold(f64::INFINITY,f64::min);
                let hole = faces.iter().position(|(s,outline,_)| l.pts.iter().copied()
                    .max_by(|&p,&q| off(outline,p).total_cmp(&off(outline,q))).is_some_and(|p| within(outline,p,s.periods())));
                let loop_ = turned(l.coedges,(l.area > 0.) == (reversed != hole.is_some()));
                match hole { Some(i) => faces[i].2.push(loop_),None => faces.push((surface,l.pts,vec![loop_])) }
            }
            for (surface,_,loops) in faces { out.face(Face {surface,reversed,loops,name:["a","b"][k].into()}); }
        }
    }
    out.measure_tolerances();
    // what the Booleans after it know of its canal: its contact with each face it touches
    let canal = out.faces().iter().map(|f| &f.surface).find(|s| matches!(s,Surface::BSpline(_,n) if **n == net)).cloned();
    if let Some(canal) = canal {
        for k in 0..2 {
            let faces: BTreeSet<usize> = touched[k].iter().map(|t| t.0).collect();
            for f in faces {
                let s = &b.faces()[f].surface;
                let on: Vec<BSpline> = touched[k].iter().filter(|t| t.0 == f).map(|t| contacts[k].segment(t.1)).collect();
                if !analytic(s) && !on.iter().all(|c| super::super::lies_on(c,s,tol)) { continue }
                let curves = on.into_iter().map(|c| Curve::BSpline(Arc::new(c))).collect();
                out.give(super::super::super::topo::Given {surfaces:[canal.clone(),s.clone()],curves,touches:Vec::new()});
            }
        }
    }
    let piece = out.finish_checked(10.*tol.max(worst))?;
    let on: Vec<(V,f64,bool)> = ends.iter().zip(ran_on).enumerate().map(|(j,(e,on))| (e.outward,on,j == 1)).collect();
    let piece = cut_about_ends(b,&chain,piece,&trims,&on,reach,r,tol,&|| super::super::sections_along(&frame_at,&|_| r))?;
    Ok(Rolled {piece,chain,spine,contacts,concave,r,reach,trims})
}
