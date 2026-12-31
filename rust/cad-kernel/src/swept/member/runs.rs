//! Depth along the inverse trajectory (#1121 §3). A signed distance at
//! *any* centre c bounds the distance at q from below by φ(c) − |q−c|.
//! A centre on the outward normal supplies a supporting sphere, its
//! curvature determined by the clearance actually measured there. This
//! remains a bound through a change of nearest face, edge or vertex.
use super::{Burial,Charged,MOST_READS,Swept,Unsettled,V};
use crate::geom::Surface;
use crate::query::{Feature,Feet,Located,Nearest,Place};
use crate::trajectory::Trajectory;
use crate::util::interval::Interval;
use crate::util::space::{add,distance,dot,scale,sub};

/// Local to one ordered sequence of queries. Neither a cached instant
/// nor a Newton seed is proof of membership at the next point.
#[derive(Default)]
pub(in crate::swept) struct Depth {
    feet: Feet,
    last: Option<Burial>,
}

#[derive(Clone,Copy)]
struct Read { s: f64,q: V,b: Burial }

/// A cut only needs a witness on the buried side of its bracket.
/// The two minimum queries also refine the witness itself.
#[derive(Clone,Copy)]
pub(super) enum Goal { Cut(f64),Buried(f64),Least }

type Own<'a> = (f64,&'a dyn Fn(Feature)->bool);

impl Depth {
    /// Reuse the buried bracket's witness when halving a lattice edge.
    pub(in crate::swept) fn seed(&mut self,b: Option<Burial>) { self.last = b }

    pub(in crate::swept) fn cut(&mut self,swept: &Swept,x: V,samples: usize,eps: f64,own: Own)
        -> Result<Option<Burial>,Unsettled> {
        self.search(swept,x,samples,Goal::Cut(eps),Some(own))
    }

    /// Query the whole inverse orbit against the original B-rep. The
    /// supplied visit is a starting point, never a time window. An interior
    /// sample disproves exposure, but a miss must exhaust the search.
    pub(in crate::swept) fn cover(&mut self,source: &Located,path: &Trajectory,
        [a,b]: [f64;2],x: V,eps: f64,visit: f64) -> Result<Option<Burial>,Unsettled> {
        let best = self.orbit(source,path,[a,b],x,-eps,visit)?;
        if let Some(w) = best.filter(|w| w.depth < -eps) {
            let m = path.pose(w.at).map_err(|e| Unsettled::Unread(e.msg))?;
            if source.solid_place(m.inverse().point(x)) != Place::In {
                return Err(Unsettled::Near {at:w.at})
            }
            return Ok(Some(w))
        }
        Ok(None)
    }

    /// A positive lower bound over *all* poses. Hitting the read limit
    /// or failing to locate a foot leaves the ball unproved. The source's
    /// mesh, where given, settles the poses that stand well off it, and
    /// only the rest are read exactly: most of an orbit is nowhere near.
    pub(in crate::swept) fn clears(&mut self,(source,mesh): (&Located,Option<&super::Solid>),path: &Trajectory,
        span: [f64;2],x: V,radius: f64,visit: f64) -> bool {
        if !(radius > 0. && radius.is_finite()) { return false }
        let mut left = mesh.and_then(|mesh| beside(mesh,path,span,x,radius)).unwrap_or_else(|| vec![span]);
        // The visit's own stretch first, the likeliest to come too near.
        left.sort_by_key(|&[a,b]| !(a <= visit && visit <= b));
        left.into_iter().all(|part| {
            matches!(self.orbit(source,path,part,x,radius,visit),Ok(Some(w)) if w.depth >= radius)
        })
    }

    fn orbit(&mut self,source: &Located,path: &Trajectory,
        [a,b]: [f64;2],x: V,target: f64,visit: f64) -> Result<Option<Burial>,Unsettled> {
        let domain = Interval::new(a,b).map_err(|_| Unsettled::Unbounded)?;
        let (speed,acc) = match path.inverse_point_rates(x,domain) {
            Ok([speed,acc]) => (speed,Some(acc)),
            Err(_) => (path.inverse_point_speed_bound(x,domain)
                .map_err(|_| Unsettled::Unbounded)?,None),
        };
        let size = source.size();
        let tol = crate::geom::tolerance(size)*0.1;
        let mut run = Run {tool:None,path,source:(source,1.),x,feet:&mut self.feet,
            acc,speed,size,tol,goal:Goal::Cut(-target),own:None,best:None,
            charged:Charged {x,owed:0},reads:0};
        let hint = self.last.map(|d| d.at).filter(|&s| a<=s && s<=b)
            .or_else(|| (a<=visit && visit<=b).then_some(visit));
        let best = run.least(a,b,hint.or(Some(a)),16)?;
        self.last = best;
        Ok(best)
    }

    pub(super) fn search(&mut self,swept: &Swept,x: V,samples: usize,goal: Goal,own: Option<Own>)
        -> Result<Option<Burial>,Unsettled> {
        let [a,b] = [swept.roll[0].min(swept.roll[1]),swept.roll[0].max(swept.roll[1])];
        if let Trajectory::Pieces(pieces) = swept.path {
            let mut best: Option<Burial> = None;
            for piece in pieces.pieces() {
                let roll = [a.max(piece.over[0]),b.min(piece.over[1])];
                if roll[0] >= roll[1] { continue }
                let part = swept.part(&piece.path,roll);
                if let Some(d) = self.search(&part,x,samples,goal,own)? {
                    if best.is_none_or(|w| d.depth < w.depth) { best = Some(d) }
                }
            }
            self.last = best;
            return Ok(best)
        }
        let domain = Interval::new(a,b).map_err(|_| Unsettled::Unbounded)?;
        let (speed,acc) = swept.rates(x,domain)?;
        let size = distance(swept.tool.bounds.0,swept.tool.bounds.1);
        let tol = crate::geom::tolerance(size)*0.1;
        let mut run = Run {tool:Some(swept.tool),path:swept.path,
            source:(&swept.tool.held.0,swept.tool.held.1),x,feet:&mut self.feet,acc,speed,size,tol,goal,own,best:None,
            charged:Charged {x,owed:0},reads:0};
        let hint = self.last.map(|d| d.at).filter(|&s| a <= s && s <= b);
        let found = run.least(a,b,hint,samples)?;
        self.last = found;
        Ok(found)
    }
}

/// The stretches of `span`, in order, over which the mesh does not tell
/// `x` to stand `target` or more outside the source. None where the
/// speed of `x` is not bounded.
fn beside(mesh: &super::Solid,path: &Trajectory,[a,b]: [f64;2],x: V,target: f64) -> Option<Vec<[f64;2]>> {
    let domain = Interval::new(a,b).ok()?;
    let speed = path.inverse_point_rates(x,domain).map(|r| r[0])
        .or_else(|_| path.inverse_point_speed_bound(x,domain)).ok()?;
    let mut out: Vec<[f64;2]> = Vec::new();
    let (mut stack,mut cells) = (vec![[a,b]],0);
    while let Some([l,r]) = stack.pop() {
        let (s,run) = (0.5*(l+r),0.5*(r-l)*speed);
        cells += 1;
        let off = mesh.outside(path.pose(s).ok()?.inverse().point(x));
        if off.is_some_and(|d| d-run >= target) { continue }
        if run > 2.*mesh.sag && s > l && s < r && cells <= MOST_READS {
            stack.extend([[s,r],[l,s]]);
            continue
        }
        match out.last_mut() {
            Some(last) if last[1] == l => last[1] = r,
            _ => out.push([l,r]),
        }
    }
    Some(out)
}

struct Run<'a> {
    // The exact source is sufficient for the interval search. The meshed
    // tool, when present, only supplies optional accelerators.
    tool: Option<&'a super::Solid>, path: &'a Trajectory, source: (&'a Located<'a>,f64),
    x: V, feet: &'a mut Feet, acc: Option<f64>,speed: f64,
    size: f64,tol: f64,goal: Goal,own: Option<Own<'a>>,
    best: Option<Burial>,charged: Charged,reads: usize,
}

impl Run<'_> {
    fn point(&self,s: f64) -> Result<V,Unsettled> {
        Ok(self.path.pose(s).map_err(|e| Unsettled::Unread(e.msg))?.inverse().point(self.x))
    }

    fn exact(&mut self,q: V,reach: f64) -> Result<Nearest,Unsettled> {
        let (located,k) = self.source;
        let p = scale(q,k);
        let n = located.nearest_warm(p,reach*k,self.feet)
            .or_else(|| located.nearest_warm(p,f64::INFINITY,self.feet));
        if let Some(n) = n { return Ok(Nearest {signed:n.signed/k,..n}) }
        // At an edge the location query can report On with no sign.
        let (d,feature) = located.nearest_unsigned(p,f64::INFINITY).ok_or(Unsettled::Unbounded)?;
        if d > located.tol.length() { return Err(Unsettled::Unbounded) }
        let at = match feature {
            Feature::Face {face,uv} => located.b.faces()[face].surface.point(uv),
            Feature::Edge {edge,t} => located.b.edges()[edge].point(t,located.b.vertices()),
        };
        Ok(Nearest {feature,at,signed:0.})
    }

    fn read(&mut self,s: f64,q: V,reach: f64) -> Result<Read,Unsettled> {
        self.reads += 1;
        if self.reads > MOST_READS { return Err(Unsettled::Unbounded) }
        if !self.charged.read() { return Err(Unsettled::Stopped) }
        let mut nearest = self.exact(q,reach)?;
        if let Some((t,carrier)) = self.own {
            if s == t && nearest.signed.abs() <= self.tol && carrier(nearest.feature) { nearest.signed = 0. }
        }
        let b = Burial {at:s,depth:nearest.signed,nearest};
        if self.best.is_none_or(|d| b.depth < d.depth) { self.best = Some(b) }
        Ok(Read {s,q,b})
    }

    fn answered(&self) -> bool {
        matches!(self.goal,Goal::Cut(e) if self.best.is_some_and(|b| b.depth < -e))
    }

    // A pure turn tangent to every bounding surface leaves the entire
    // intersection invariant. This includes the caps of an axial drum.
    fn slides(&self) -> bool {
        let Some(s) = self.path.screw().filter(|s| s.is_turn()) else { return false };
        let Some((faces,k)) = self.tool.and_then(|tool| tool.exact.as_ref()) else { return false };
        faces.iter().all(|(f,_)| {
            let frame = f.frame();
            let parallel = crate::util::space::cross(s.axis,frame.z) == [0.;3];
            let centred = crate::util::space::cross(s.axis,sub(frame.o,scale(s.origin,*k))) == [0.;3];
            match f {
                Surface::Plane(_) => parallel,
                Surface::Sphere(..) => centred,
                _ => parallel && centred,
            }
        })
    }

    // At a concave corner one ball cannot support both walls. Instead
    // exclude every face from the orbit segment, using independent
    // unsigned distances. Continuity then preserves the exterior sign
    // of a known clear endpoint. A missing foot proves nothing.
    fn disjoint(&mut self,l: Read,r: Read,sag: f64,target: f64) -> bool {
        let source = self.source.0;
        // Reserve positive clearance even when the closest face changes.
        let margin = sag+source.tol.length()+target.max(0.);
        let (a,b) = if l.b.depth >= r.b.depth { (l,r) } else { (r,l) };
        if a.b.depth <= margin || b.b.depth <= margin { return false }
        let width = distance(a.q,b.q);
        if width > self.size*0.002 { return false }
        let radius = self.size*0.002;
        for i in 0..source.b.faces().len() {
            let (lo,hi) = source.face_box(i);
            if (0..3).any(|j| a.q[j].min(b.q[j]) > hi[j]+margin
                            || a.q[j].max(b.q[j]) < lo[j]-margin) { continue }
            // (a face whose tiles all stand far enough is left at that, its foot not looked for)
            if source.patch_gap(i,a.q) > width+margin { continue }
            let Some((d,q)) = source.face_foot(i,a.q,self.feet) else { return false };
            if d > width+margin { continue }
            if d <= margin { return false }
            let c = add(a.q,scale(sub(a.q,q),radius/d));
            let need = radius.max(distance(c,b.q))+margin;
            if need >= radius+d { return false }
            if source.patch_gap(i,c) > need { continue }
            let Some((gap,_)) = source.face_foot(i,c,self.feet) else { return false };
            if gap <= need { return false }
        }
        true
    }

    /// Over [l,r] the trajectory departs from its chord by at most
    /// A (r−l)²/8. The maximum distance of the chord from any centre is
    /// attained at an end. Use the sharper of both endpoint bounds.
    fn clear(&mut self,l: Read,r: Read,target: f64) -> Result<bool,Unsettled> {
        let h = (r.s-l.s)*0.5;
        let d = l.b.depth.min(r.b.depth);
        if d-self.speed*h >= target { return Ok(true) }
        let Some(acc) = self.acc else { return Ok(false) };
        let sag = 0.5*acc*h*h;
        if d-0.5*distance(l.q,r.q)-sag >= target { return Ok(true) }
        if d-sag < target { return Ok(false) }
        if let Some((faces,k)) = self.tool.and_then(|tool| tool.exact.as_ref()) {
            // Convex implicit faces admit an infinite-radius support.
            for (f,sign) in faces {
                if !matches!(f,Surface::Plane(_)) && (*sign < 0. || matches!(f,Surface::Torus(..))) { continue }
                let p = scale(l.q,*k);
                let v = f.implicit(p)*sign/k;
                if v+(sign*dot(f.gradient(p),sub(r.q,l.q))).min(0.)-sag >= target { return Ok(true) }
            }
        }
        // One ball settles nearly every stretch short enough for it. The faces
        // one at a time are asked where another of them stands in its way.
        Ok(match self.supported(l,r,sag,target)? {
            Some(true) => true,
            Some(false) => self.tool.is_none() && self.disjoint(l,r,sag,target),
            None => false,
        })
    }

    /// Whether a ball resting on the source at the nearer end is outside it
    /// and holds the whole stretch. None where the stretch is too long for
    /// any there, which halving it mends.
    fn supported(&mut self,l: Read,r: Read,sag: f64,target: f64) -> Result<Option<bool>,Unsettled> {
        let near = if l.b.depth <= r.b.depth { l } else { r };
        let n = near.b.nearest;
        let (located,k) = self.source;
        let normal = match n.feature {
            Feature::Face {face,uv} => {
                let f = &located.b.faces()[face];
                f.surface.normal(uv).map(|v| if f.reversed { scale(v,-1.) } else { v })
            }
            _ if n.signed.abs() > self.tol => Some(scale(sub(near.q,scale(n.at,1./k)),1./n.signed)),
            _ => None,
        };
        let Some(normal) = normal else { return Ok(Some(false)) };
        let radius = self.size*0.02;
        let c = add(near.q,scale(normal,radius));
        let need = distance(c,l.q).max(distance(c,r.q))+sag+target;
        if need > radius+n.signed { return Ok(None) }
        Ok(Some(self.exact(c,radius+n.signed.abs()+self.tol)?.signed >= need))
    }

    /// A helical section supplies a lower bound directly in the
    /// carriers' coordinates. Minimise that bound to propose a witness.
    /// Only an exact foot can establish burial. If the proposal misses
    /// the threshold, fall back to the general distance search.
    fn band(&mut self,band: &super::band::Band,acc: f64,eps: f64,a: f64,b: f64,hint: Option<f64>)
        -> Result<bool,Unsettled> {
        let k = self.source.1;
        let mut best = (f64::INFINITY,a);
        let mut stack = vec![(a,b)];
        // A minimum at a roll end must name the posed face exactly.
        for s in [Some(a),Some(b),hint].into_iter().flatten() {
            let v = band.bound(scale(self.point(s)?,k),[0.;3],0.,0.).0/k;
            if v < best.0 { best = (v,s) }
        }
        let mut cells = 0;
        while let Some((l,r)) = stack.pop() {
            cells += 1;
            if cells > MOST_READS { return Ok(false) }
            if !self.charged.read() { return Err(Unsettled::Stopped) }
            let s = (l+r)*0.5;
            let m = self.path.at(s).map_err(|e| Unsettled::Unread(e.msg))?.inverse();
            let (v,lower) = band.bound(scale(m.point(self.x),k),scale(m.velocity(self.x),k),acc*k,(r-l)*0.5);
            if v/k < best.0 { best = (v/k,s) }
            // Until a witness is proposed, every stretch must be proved
            // above the threshold. After that only improve the proposal.
            let target = if best.0 < -eps { best.0-(eps*0.001).max(10.*self.tol) } else { -eps };
            if lower/k >= target { continue }
            if s <= l || s >= r { return Ok(false) }
            stack.push((l,s));
            stack.push((s,r));
        }
        if best.0 >= -eps { return Ok(true) }
        let q = self.point(best.1)?;
        self.read(best.1,q,-best.0+100.*self.tol)?;
        Ok(self.answered())
    }

    fn least(&mut self,a: f64,b: f64,hint: Option<f64>,samples: usize) -> Result<Option<Burial>,Unsettled> {
        let q = self.point(a)?;
        if a == b || self.speed == 0. || self.slides() { return Ok(Some(self.read(a,q,f64::INFINITY)?.b)) }
        if let (Some(band),Some(acc),Goal::Cut(eps) | Goal::Buried(eps)) = (self.tool.and_then(|t| t.band.as_ref()),self.acc,self.goal) {
            if self.band(band,acc,eps,a,b,hint)? { return Ok(self.best) }
        }
        let mut initial = Vec::with_capacity(4);
        // A neighbour's instant first. Only a cold run needs the mesh.
        if let Some(t) = hint {
            initial.push(self.read(t,self.point(t)?,self.size)?);
            if self.answered() { return Ok(self.best) }
        } else if let Some(tool) = self.tool {
            let m = (a+b)*0.5;
            let p = self.point(m)?;
            let (d,inside) = tool.signed_near(p);
            let sag = tool.sag;
            if !inside && d-sag > self.speed*(b-a)*0.5 { return Ok(None) }
            initial.push(self.read(m,p,d+2.*sag)?);
            if self.answered() { return Ok(self.best) }
        }
        for s in [a,b,self.own.map_or(a,|o| o.0)] {
            if s < a || s > b || initial.iter().any(|p| p.s == s) { continue }
            let q = self.point(s)?;
            let reach = initial[0].b.depth.abs()+distance(initial[0].q,q)+self.tol;
            initial.push(self.read(s,q,reach)?);
            if self.answered() { return Ok(self.best) }
        }
        initial.sort_by(|a,b| a.s.total_cmp(&b.s));
        let mut stack = Vec::with_capacity(samples.clamp(4,32));
        for w in initial.windows(2) { stack.push((w[0],w[1])) }
        while let Some((l,r)) = stack.pop() {
            let best = self.best.unwrap().depth;
            let target = match self.goal {
                Goal::Cut(e) => -e,
                Goal::Buried(e) if best >= -e => -e,
                _ => best-self.tol,
            };
            if self.clear(l,r,target)? { continue }
            let s = (l.s+r.s)*0.5;
            if !(s > l.s && s < r.s) { return Err(Unsettled::Near {at:s}) }
            let p = self.point(s)?;
            let reach = (l.b.depth.abs()+distance(p,l.q)).min(r.b.depth.abs()+distance(p,r.q))+self.tol;
            if target <= 0. {
                if let (Some(band),Some(acc)) = (self.tool.and_then(|t| t.band.as_ref()),self.acc) {
                    let k = self.source.1;
                    let v = self.path.at(s).map_err(|e| Unsettled::Unread(e.msg))?.inverse().velocity(self.x);
                    if band.bound(scale(p,k),scale(v,k),acc*k,(r.s-l.s)*0.5).1/k >= target { continue }
                }
            }
            let mid = self.read(s,p,reach)?;
            if self.answered() { return Ok(self.best) }
            stack.push((l,mid));
            stack.push((mid,r));
        }
        Ok(self.best)
    }
}

#[cfg(test)]
mod orbit_tests {
    use super::*;
    use crate::build;
    use crate::query::Located;

    #[test]
    fn a_short_visit_outside_the_seed_bracket_hides_the_point() {
        // The tiny component hits the point for only 1/30000 of the
        // motion, between both the seed and the initial dyadic probes.
        let ball = |x,y,r| build::sphere([x,y,0.],[0.,0.,1.],r).unwrap();
        let path = Trajectory::bezier_tumble([0.;3],
            [[0.;3],[2.,0.,0.],[4.,0.,0.],[6.,0.,0.]],[0.;3]).unwrap();
        let tool = ball(0.,-1.,1.).joined(&ball(3.1234,0.,1e-4));
        let source = Located::new(&tool,1e-9);
        let mut depth = Depth::default();
        let query = |d:&mut Depth,p,range| d.cover(&source,&path,range,p,1e-7,0.75).unwrap();
        let p = [4.5,0.,0.];
        let inside = query(&mut depth,p,[0.,1.]).unwrap();
        assert!((6.*inside.at + 3.1234 - 4.5).abs() < 1e-4);
        assert!(inside.depth < -1e-7);
        // Neither the previous witness nor its source feature may
        // stand in for the new point's distance.
        assert!(query(&mut depth,[4.5,0.001,0.],[0.,1.]).is_none());
        assert!(query(&mut depth,p,[0.5,1.]).is_none());
    }

    #[test]
    fn positive_clearance_is_stronger_than_no_burial() {
        let tool = build::sphere([0.;3],[0.,0.,1.],1.).unwrap();
        let source = Located::new(&tool,1e-10);
        let path = Trajectory::bezier_tumble([0.;3],
            [[0.;3],[2.,0.,0.],[4.,0.,0.],[6.,0.,0.]],[0.;3]).unwrap();
        // Closest approach is in the interior of the time range.
        let p = [2.137,1.00001,0.];
        let mut d = Depth::default();
        assert!(d.clears((&source,None),&path,[0.,1.],p,9e-6,0.9));
        assert!(!d.clears((&source,None),&path,[0.,1.],p,11e-6,0.9));
        assert!(!d.clears((&source,None),&path,[0.,1.],p,f64::NAN,0.9));
    }

    #[test]
    fn cap_burial_and_tangent_contact_have_different_outcomes() {
        let tool = build::sphere([0.;3],[0.,0.,1.],1.).unwrap();
        let source = Located::new(&tool,1e-9);
        let mut depth = Depth::default();
        let path = Trajectory::bezier_tumble([0.;3],
            [[0.;3],[2.,0.,0.],[4.,0.,0.],[6.,0.,0.]],[0.;3]).unwrap();
        for x in [-1.,7.] {
            let at = if x < 0. {0.} else {1.};
            let p = [x+(3.-x)*1e-5,0.,0.];
            let hit = depth.cover(&source,&path,[0.,1.],p,1e-7,0.5).unwrap().unwrap();
            assert_eq!(hit.at,at);
            assert!(depth.cover(&source,&path,[0.,1.],[x,0.,0.],1e-7,0.5).unwrap().is_none());
        }
    }

    #[test]
    fn separate_supports_clear_a_slit_but_detect_a_crossing() {
        let ball = |y,r| build::sphere([0.,y,0.],[0.,0.,1.],r).unwrap();
        let slit = ball(1.000001,1.).joined(&ball(-1.000001,1.));
        let path = Trajectory::bezier_tumble([0.;3],
            [[0.;3],[1.,0.,0.],[2.,0.,0.],[3.,0.,0.]],[0.;3]).unwrap();
        let clear = |tool,target| {
            let source = Located::new(tool,1e-10);
            let mut run = Run {tool:None,path:&path,source:(&source,1.),x:[0.;3],
                feet:&mut Feet::default(),acc:Some(0.),speed:3.,size:tool.size(),tol:1e-10,
                goal:Goal::Cut(1e-7),own:None,best:None,charged:Charged{x:[0.;3],owed:0},reads:0};
            let l = run.read(0.,[2e-5,0.,0.],1.).unwrap();
            let r = run.read(4e-5/3.,[-2e-5,0.,0.],1.).unwrap();
            run.disjoint(l,r,0.,target)
        };
        assert!(clear(&slit,0.));
        assert!(clear(&slit,5e-7));
        assert!(!clear(&slit,1.1e-6));
        let obstructed = slit.joined(&ball(0.,5e-7));
        assert!(!clear(&obstructed,0.));
        let source = Located::new(&obstructed,1e-10);
        let mut d = Depth::default();
        assert!(d.cover(&source,&path,[0.,4e-5/3.],[2e-5,0.,0.],1e-7,0.).unwrap().is_some());
    }
}
