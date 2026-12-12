//! A fan's limits, g(t,s) = n(t) · v_s(C(t)) = 0 on each incident face (#1121 §2).
//! Search in the edge's and the roll's own parameters. The swept edge can fold or
//! pass through itself, so distances between its images in space cannot identify roots.
use super::closed::Unbuilt;
use super::smooth::{Along,Smooth};
use crate::geom::{Curve,Surface,Uv};
use crate::jets::{self,J,J3};
use crate::topo::{Edge,EdgeCurve,Pcurve};
use crate::trajectory::{Trajectory,Twist};
use crate::util::interval::{Iv,Num};
use crate::util::isolate;
use crate::util::space::{cross,dot,add,scale,norm};
use crate::util::taylor::{constant3,cross as product,dot as inner};
use crate::zero_set::{self,Bound,Field,Rect,Value};
use std::{cell::RefCell,collections::BTreeMap};

/// A connected piece in (instant, chain number), before it is assigned to the
/// wall of this group. Pieces stop at edge joints, where the chain speed changes.
pub(super) struct Rail {
    pub chain: usize,
    pub group: usize,
    pub points: Vec<(f64,f64)>,
}

struct Side<'a> {
    curve: &'a Curve,
    edge: &'a Edge,
    surface: &'a Surface,
    image: &'a Pcurve,
    vertices: &'a [crate::topo::Vertex],
}

impl<'a> Side<'a> {
    fn new(read: &'a Smooth,e: usize,f: usize) -> Result<Self,Unbuilt> {
        let face = &read.brep.faces()[f];
        let edge = &read.brep.edges()[e];
        let EdgeCurve::Curve(curve) = &edge.curve else { return Err(Unbuilt::failed("a sharp edge has no curve")) };
        let co = face.loops.iter().flatten().find(|co| co.edge.index() == e)
            .ok_or_else(|| Unbuilt::failed(format!("edge {e} has no image on face {f}")))?;
        Ok(Self {curve,edge,surface:&face.surface,image:&co.pcurve,vertices:read.brep.vertices()})
    }

    /// The point and an unnormalised normal. Seed t in variable zero and the
    /// surface's two parameters independently in variables one and two. Thus
    /// differentiating the cross product along t also differentiates the pcurve.
    fn geometry(&self,t: J) -> Option<(J3,J3)> {
        let cut = self.curve.defined::<crate::blend::SheetCut>();
        // A plane cutting a screwed ruling at v=t gives u = (h - n·S(0,v))/(n·S_u).
        let cut_u = || {
            let c = cut?;
            if !c.held.is_empty() { return None }
            let p = jets::defined_surface(&*c.blend,J::var(1,Iv::point(0.)),t)?;
            let n = constant3(c.n);
            Some((J::of(c.h)-inner(n,p))/inner(n,p.map(|x| x.partial(1))))
        };
        if let Surface::Plane(f) = self.surface {
            let p = match cut { Some(c) => jets::defined_surface(&*c.blend,cut_u()?,t)?,None => jets::curve(self.curve,t)? };
            return Some((p,constant3(cross(f.x,f.y))))
        }
        let [mut u,mut v] = match self.image {
            Pcurve::Line {a,b} => {
                let [l,h] = self.edge.t;
                let x = (t-J::of(l))/(J::of(h)-J::of(l));
                [0,1].map(|k| J::of(a[k])+x*(J::of(b[k])-J::of(a[k])))
            }
            Pcurve::Curve(c) => { let p = jets::curve(c,t)?; [p[0],p[1]] }
            Pcurve::Inverse {..} => match self.surface {
                Surface::Defined(_,d) if cut.is_some_and(|c| d.of::<crate::blend::Blend>() == Some(&*c.blend)) => [cut_u()?,t],
                // On a cylinder or cone use the radial vector directly. This also
                // works across the angular seam of a trimmed circle.
                Surface::Cylinder(f,_) | Surface::Cone(f,_,_) => {
                    let p = jets::curve(self.curve,t)?;
                    let q = std::array::from_fn(|i| p[i]-J::of(f.o[i]));
                    let z = inner(q,constant3(f.z));
                    let (sa,ca,r) = match self.surface {
                        Surface::Cone(_,r,a) => { let (s,c) = J::of(*a).sin_cos(); (s,c,J::of(*r)+z*s/c) }
                        _ => (J::of(0.),J::of(1.),J::of(0.)),
                    };
                    let n = std::array::from_fn(|i| (q[i]-z.scaled(f.z[i]))*ca-(r*sa).scaled(f.z[i]));
                    return Some((p,n))
                }
                _ => return None,
            },
        };
        u.c[2] = Iv::point(1.);
        v.c[3] = Iv::point(1.);
        let p = jets::surface(self.surface,u,v)?;
        Some((p,product(p.map(|x| x.partial(1)),p.map(|x| x.partial(2)))))
    }

    /// Fast point reading for the march. The bound below uses the same unnormalised g.
    fn at(&self,t: f64,w: &Twist,dw: &Twist) -> Value<()> {
        let (uv,[a,b]) = match (self.surface,self.curve.defined::<crate::blend::SheetCut>()) {
            (Surface::Defined(..),Some(cut)) => { let (u,du) = cut.u(t); ([u,t],[du,1.]) }
            _ => self.image.at_and_derivative(t,self.edge,self.surface,self.vertices),
        };
        let (p,u,v) = self.surface.d1(uv);
        let n = cross(u,v);
        let (uu,uv,vv) = super::smooth::partials(self.surface,uv,u,v);
        let along = |x,y| add(scale(x,a),scale(y,b));
        let dn = add(cross(along(uu,uv),v),cross(u,along(uv,vv)));
        let vel = w.velocity(p);
        let dt = dot(dn,vel)+dot(n,cross(w.omega,along(u,v)));
        Value {f:dot(n,vel),grad:Some([dt,dot(n,dw.velocity(p))]),at:()}
    }
}

// g is the scalar product (n, C × n) · (v₀, ω). Each factor depends on
// only one coordinate. Cache its value and first two derivatives on dyadic
// intervals, shared by all the boxes and edge restrictions that use them.
type Factor = [[Iv;6];3];
type Cache = RefCell<BTreeMap<[u64;2],Factor>>;

fn factor(cache: &Cache,x: Iv,read: impl FnOnce(J) -> Option<[J;6]>) -> Option<Factor> {
    let key = x.bounds()?.map(f64::to_bits);
    if let Some(r) = cache.borrow().get(&key) { return Some(*r) }
    let y = read(J::var(0,x))?;
    let r = [y.map(|v| v.value()),y.map(|v| v.d(0)),y.map(|v| v.c[4].times(2.))];
    cache.borrow_mut().insert(key,r);
    Some(r)
}

fn pair(a: J3,b: J3) -> [J;6] { [a[0],a[1],a[2],b[0],b[1],b[2]] }

fn scalar(a: [Iv;6],b: [Iv;6]) -> Iv {
    (0..6).fold(Iv::point(0.),|sum,k| sum+a[k]*b[k])
}

struct Contact<'a> {
    side: Side<'a>,
    path: &'a Trajectory,
    geometry: Cache,
    motion: Cache,
    roll: [f64;2],
}

impl Contact<'_> {
    fn edge(&self,t: Iv) -> Option<Factor> {
        factor(&self.geometry,t,|x| {
            let (p,n) = self.side.geometry(x)?;
            Some(pair(n,product(p,n)))
        })
    }

    fn twist(&self,s: Iv) -> Option<Factor> {
        factor(&self.motion,s,|x| {
            let (w,v) = jets::body(&jets::motion(self.path,x)?,0);
            Some(pair(v,w))
        })
    }

    /// Centre the derivatives as well as g. On a nearly sliding flank the two
    /// terms in the scalar product almost cancel even over a substantial arc.
    fn enclosure(&self,t: Iv,s: Iv) -> Option<Bound> {
        let (a,b) = (self.edge(t)?,self.twist(s)?);
        let (m,n) = (Iv::point(t.mid()),Iv::point(s.mid()));
        let (p,q) = (self.edge(m)?,self.twist(n)?);
        let (h,k) = (t-m,s-n);
        let mixed = scalar(a[1],b[1]);
        let dt = scalar(a[1],b[0]).meet(scalar(p[1],q[0])+h*scalar(a[2],b[0])+k*mixed);
        let ds = scalar(a[0],b[1]).meet(scalar(p[0],q[1])+h*mixed+k*scalar(a[0],b[2]));
        let value = scalar(a[0],b[0]).meet(scalar(p[0],q[0])+h*dt+k*ds);
        Some(Bound {value,grad:Some([dt,ds])})
    }
}

impl Field for Contact<'_> {
    type At = ();
    fn least(&self,[t,s]: Uv) -> Option<Value<()>> {
        Some(self.side.at(t,&Twist::body(self.path.at(s).ok()?),&super::general::rate(self.path,s).ok()?))
    }
    fn along(&self,uv: Uv,_:&()) -> Option<Value<()>> { self.least(uv) }
    fn surface(&self,[t,s]: Uv) -> (crate::V,crate::V,crate::V) {
        let dt = 1./(self.side.edge.t[1]-self.side.edge.t[0]);
        let ds = 1./(self.roll[1]-self.roll[0]);
        ([(t-self.side.edge.t[0])*dt,(s-self.roll[0])*ds,0.],[dt,0.,0.],[0.,ds,0.])
    }
    fn bound(&self,[[a,b],[c,d]]: Rect) -> Option<Bound> {
        Some(self.enclosure(Iv::new(a,b),Iv::new(c,d)).unwrap_or(Bound {value:Iv::ANY,grad:Some([Iv::ANY;2])}))
    }
}

/// The constant-twist case includes a whole rail of double roots. Its
/// gradient vanishes there, so a regular level-set march cannot follow it.
fn isolated(side: &Side,w: &Twist) -> Result<Vec<f64>,Unbuilt> {
    let [a,b] = side.edge.t;
    let width = b-a;
    // On a planar conic the equation is a sinusoid. Treat a stationary
    // zero as one root, and a whole sliding edge as having no isolated limit.
    if let Surface::Plane(plane) = side.surface {
        use crate::contact::{Sinusoid,RingRoots};
        let n = cross(plane.x,plane.y);
        let rate = |d| dot(n,cross(w.omega,d));
        let conic = match side.curve {
            Curve::Circle(f,r) => Some((f,r,r)),
            Curve::Ellipse(f,r,q) => Some((f,r,q)),
            Curve::Line {p,d} => {
                let slope = rate(*d);
                if slope == 0. { return Ok(Vec::new()) }
                let t = -dot(n,w.velocity(*p))/slope;
                return Ok((a..=b).contains(&t).then_some(t).into_iter().collect())
            }
            _ => None,
        };
        if let Some((f,r,q)) = conic {
            use std::f64::consts::TAU;
            let g = Sinusoid {a:r*rate(f.x),b:q*rate(f.y),c:dot(n,w.velocity(f.o))};
            let roots = match g.roots(16.*f64::EPSILON*(g.a.abs()+g.b.abs()+g.c.abs())) {
                RingRoots::All | RingRoots::None => Vec::new(),
                RingRoots::Double(t) => vec![t],
                RingRoots::Two(ts) => ts.to_vec(),
            };
            return Ok(roots.into_iter().flat_map(|t| {
                let lo = ((a-t)/TAU).ceil() as i64;
                let hi = ((b-t)/TAU).floor() as i64;
                (lo..=hi).map(move |k| t+k as f64*TAU)
            }).collect())
        }
    }
    if let Pcurve::Line {a,b} = side.image {
        if a[1] == b[1] && side.surface.ring_contact(a[1],w).is_some_and(|g| g.a == 0. && g.b == 0. && g.c == 0.) {
            return Ok(Vec::new())
        }
    }
    let error = || Unbuilt::failed(format!("cannot enclose contact of {} on {}",side.curve.kind(),side.surface.kind()));
    let value = |t: Iv| -> Option<J> {
        let (p,n) = side.geometry(J::var(0,t))?;
        let v = product(constant3(w.omega),p);
        Some(inner(n,std::array::from_fn(|i| v[i]+J::of(w.v0[i]))))
    };
    let g = |t| side.at(t,w,&Twist {omega:[0.;3],v0:[0.;3]});
    let at = |t| { let v = g(t); (v.f,v.grad.unwrap()[0]) };
    let over = value(Iv::new(a,b)).ok_or_else(error)?;
    let size = norm(w.v0)+norm(w.omega)*norm(side.curve.point(0.5*(a+b)));
    // A sliding plane has no isolated limit on any of its edges.
    if let Some([c,u,v]) = side.surface.plane_contact(w) {
        if c == 0. && u == 0. && v == 0. { return Ok(Vec::new()) }
    }
    if !over.value().has_zero() { return Ok(Vec::new()) }
    let parts = isolate::Parts {
        at:&at,
        value:&|x| value(Iv::point(x)).map_or(Iv::ANY,|v| v.value()),
        slope:&|x,y| value(Iv::new(x,y)).map_or(Iv::ANY,|v| v.d(0)),
    };
    let near = |t| {
        let uv = side.image.at(t,side.edge,side.surface,side.vertices);
        g(t).f.abs() <= 1e-12*norm(side.surface.normal_raw(uv))*size
    };
    let roots = isolate::roots(&parts,[a,b],1e-8*width,&near).map_err(crate::KernelError::from)?;
    Ok(roots.into_iter().map(|r| r.at).collect())
}

fn fraction(span: [f64;2],rev: bool,t: f64) -> f64 {
    let u = (t-span[0])/(span[1]-span[0]);
    if rev { 1.-u } else { u }
}

impl Smooth<'_> {
    /// Each isolated root of either incident group's normal velocity. A root
    /// shared by consecutive edges belongs to the chain just once.
    pub fn certified_roots(&self,c: usize,w: &Twist) -> Result<Vec<(usize,Along)>,Unbuilt> {
        let mut out = Vec::new();
        for (k,&(e,rev)) in self.chains[c].edges.iter().enumerate() {
            for f in self.sides[e].unwrap() {
                let side = Side::new(self,e,f)?;
                for t in isolated(&side,w)? {
                    out.push((self.of_face[f].0,Along {at:k,t:fraction(side.edge.t,rev,t)}));
                }
            }
        }
        out.sort_by(|x,y| x.1.number().total_cmp(&y.1.number()).then(x.0.cmp(&y.0)));
        out.dedup_by(|x,y| x.0 == y.0 && x.1.number() == y.1.number());
        Ok(out)
    }
}

/// A frame at rest does not change the source's body twist. In particular
/// an edge sliding for the whole roll remains a run, not a row of isolated
/// roots to seek along every restriction of the rectangle.
pub(super) fn constant(path: &Trajectory) -> bool {
    match path {
        Trajectory::Twist(_) | Trajectory::Placed {..} => true,
        Trajectory::Relative {source,observer} if observer.screw().is_some_and(|s| s.is_turn() && s.is_slide()) => constant(source),
        _ => false,
    }
}

pub(super) fn rails(read: &Smooth,path: &Trajectory,roll: [f64;2]) -> Result<Vec<Rail>,Unbuilt> {
    let edges: Vec<_> = read.chains.iter().enumerate().flat_map(|(c,ch)| ch.edges.iter().enumerate()
        .flat_map(move |(k,&(e,rev))| read.sides[e].unwrap().map(|f| (c,k,e,rev,f)))).collect();
    let traced = crate::util::par::map(&edges,|&(chain,k,e,rev,f)| -> Result<Vec<Rail>,Unbuilt> {
        let side = Side::new(read,e,f)?;
        let span = side.edge.t;
        let group = read.of_face[f].0;
        let point = |[t,s]: Uv| (s,k as f64+fraction(span,rev,t));
        let mut out = Vec::new();
        if constant(path) {
            for t in isolated(&side,&Twist::body(path.at(roll[0])?))? {
                out.push(Rail {chain,group,points:roll.map(|s| point([t,s])).to_vec()});
            }
            return Ok(out)
        }
        let field = Contact {side,path,roll,geometry:Cache::default(),motion:Cache::default()};
        let fail = |why: String| Unbuilt::failed(format!("chain {chain}, edge {e}, group {group}: {why}"));
        if field.enclosure(Iv::new(span[0],span[1]),Iv::new(roll[0],roll[1])).is_none() {
            return Err(fail("cannot enclose the contact".into()))
        }
        // Both parameters run over a unit interval in the search metric.
        // The trace resolves branches to half the working digits. Each
        // meeting is then refined against the tool in world units.
        let q = zero_set::Question {rect:[span,roll],edges:&[],seeds:&[],
            tol:crate::util::fmath::HALF_READ,feature:1./64.};
        let traced = zero_set::trace(&field,&q).map_err(|err| fail(format!("{err:?}")))?;
        if traced.search.sampled != 0 || !traced.search.unresolved.is_empty() {
            return Err(fail(format!("contact unresolved at {:?}",traced.search.unresolved.first())))
        }
        for p in traced.pieces {
            if p.ends.contains(&zero_set::End::Undefined) { return Err(fail("contact ended inside the fan".into())) }
            out.push(Rail {chain,group,points:p.uv.into_iter().map(point).collect()});
        }
        Ok(out)
    });
    Ok(traced.into_iter().collect::<Result<Vec<_>,_>>()?.into_iter().flatten().collect())
}
