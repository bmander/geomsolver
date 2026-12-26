//! Component events on a sheet. On an affine sheet the squared distance
//! from a point or a line is a quadratic. Intersect with the four sides
//! and isolate both kinds of interior turn (F, F_i) = 0. Even a loop
//! wholly inside the parameter box must have such a turn.
use crate::util::fmath::Det;
use super::*;
use crate::util::interval::{Iv,Num};
use crate::util::isolate;
use crate::util::space::normalised;

type Box2 = [Uv;2]; // lower and upper corner

/// F = |p + u a + v b|² − r². Work relative to a nearby point on
/// the sheet so small loops on large faces retain their precision.
struct Section { p: V, d: [V;2], r: f64 }

impl Section {
    fn read<T: Num>(&self,[u,v]: [T;2],axis: usize) -> ([T;2],[[T;2];2]) {
        let [a,b] = self.d;
        let x = [0,1,2].map(|i| T::of(self.p[i])+u*T::of(a[i])+v*T::of(b[i]));
        let dot = |p: [T;3],q: [T;3]| p[0]*q[0]+p[1]*q[1]+p[2]*q[2];
        let row = |p| self.d.map(|q| dot(p,q.map(T::of)));
        let g = row(x);
        ([(dot(x,x)-T::of(self.r)*T::of(self.r))*T::of(0.5),g[axis]],[g,row(self.d[axis].map(T::of))])
    }

    fn events(&self,[lo,hi]: Box2,tol: f64) -> Result<Vec<Uv>,Unbuilt> {
        let mut out = Vec::new();
        let domain = [0,1].map(|i| [lo[i],hi[i]]);
        let near = |uv: Uv| self.read(uv,0).0[0].abs() <= tol*self.r;
        for i in 0..2 {
            let j = 1-i;
            let a = dot(self.d[i],self.d[i]);
            if a <= 1e-28 { continue }
            for y in domain[j] {
                let point = |t| { let mut p = [y;2]; p[i] = t; p };
                let [c,b] = self.read(point(0.),i).0;
                let poly = isolate::Poly(&[c,b,0.5*a]);
                let roots = isolate::roots(&poly,domain[i],tol*0.1,&|t| near(point(t)))
                    .map_err(crate::KernelError::from)?;
                out.extend(roots.into_iter().map(|r| point(r.at)));
            }
            // Parallel generators have no isolated turns. Both ends
            // of a ruling are already among the boundary events.
            let cross = crate::util::space::cross(self.d[0],self.d[1]);
            if dot(cross,cross) <= 1e-28 { continue }
            let system = isolate::Closures {
                at:&|uv| self.read(uv,i),
                over:&|b| self.read(b.map(|[l,h]| Iv::new(l,h)),i),
            };
            let turns = isolate::solve(&system,domain,tol*0.1,&|uv| near(uv) && self.read(uv,i).0[1].abs() <= tol)
                .map_err(crate::KernelError::from)?;
            out.extend(turns.into_iter().map(|p| p.at));
        }
        Ok(out)
    }
}

/// A segment of centres gives three branches, with domains partitioned
/// by the planes normal to the segment at its ends. An extremum outside
/// its branch cannot seed the envelope.
pub(super) fn ball(ctx: &Tracing,f: (usize,usize),touches: &mut Vec<Touch>)
    -> Result<Option<Vec<(Uv,Uv,Burial)>>,Unbuilt> {
    let surface = &ctx.candidates[f.0].faces()[f.1].surface;
    let Surface::Plane(frame) = surface else { return Ok(None) };
    let faces = ctx.read.brep.faces();
    if !ctx.swept.path.screw().is_some_and(|s| s.is_slide()) { return Ok(None) }
    if faces.iter().any(|f| f.reversed || !matches!(f.surface,Surface::Sphere(..))) { return Ok(None) }
    let mut out = Vec::new();
    for (i,face) in faces.iter().enumerate() {
        let Surface::Sphere(g,r) = &face.surface else { return Ok(None) };
        if faces[..i].iter().any(|f| matches!(&f.surface,Surface::Sphere(h,s) if g.o == h.o && s == r)) { continue }
        let [a,b] = ctx.roll;
        let (start,end) = (ctx.swept.path.pose(a)?.point(g.o),ctx.swept.path.pose(b)?.point(g.o));
        let v = sub(end,start);
        let length = norm(v);
        let axis = normalised(v);
        let [lo,hi] = ctx.located[f.0].parameter_box(f.1);
        // A slide parallel to the support plane has a whole line
        // of minima. At a double root the quadratic turn system is
        // singular. Keep its generator with both parameter images.
        let signed = |x| dot(sub(x,frame.o),frame.z);
        let height = |x| signed(x).abs();
        let nearest = usize::from(height(end) < height(start));
        let centres = [start,end];
        let h = height(centres[nearest]);
        if signed(start)*signed(end) >= 0. && h >= r-ctx.tol {
            if h > r+ctx.tol { continue }
            // With a normal component of motion only the nearest
            // end is a minimum. It gives a single point of contact.
            let ids = if dot(v,frame.z).abs() <= ctx.tol { [0,1] } else { [nearest;2] };
            let instants = ids.map(|j| ctx.roll[j]);
            let uv = ids.map(|j| surface.inverse(centres[j]));
            let p = uv.map(|x| surface.point(x));
            if p.iter().all(|&x| ctx.located[f.0].face_place(f.1,x) != Place::Out) {
                let q = ctx.swept.path.pose(instants[0])?.inverse().point(p[0]);
                let foot = ctx.read.located.uv(i,q);
                touches.push(Touch {sheet:f,uv,face:i,foot:[foot;2],instants});
            }
            continue
        }
        for (k,o) in [start,end,start].into_iter().enumerate() {
            if k > 0 && axis.is_none() { continue }
            let offset = surface.inverse(o);
            let local = |uv: Uv| [uv[0]-offset[0],uv[1]-offset[1]];
            let project = |p| match (k,axis) { (2,Some(n)) => sub(p,scale(n,dot(p,n))),_ => p };
            let section = Section {p:project(sub(surface.point(offset),o)),d:[frame.x,frame.y].map(project),r:*r};
            // A double root on the support plane is a touch. Only a
            // section reaching the buried side can be a crossing.
            if (k != 2 || dot(v,frame.z).abs() <= ctx.tol) && height(o) >= r-ctx.tol { continue }
            for uv in section.events([local(lo),local(hi)],ctx.tol)? {
                let (_,j) = section.read(uv,0);
                let uv = [uv[0]+offset[0],uv[1]+offset[1]];
                let p = surface.point(uv);
                let t = axis.map_or(0.,|n| dot(sub(p,start),n));
                if match k { 0 => t > ctx.tol,1 => t < length-ctx.tol,_ => t <= 0. || t >= length } { continue }
                let at = if k == 0 { a } else if k == 1 { b } else { a+(b-a)*t/length };
                let m = ctx.swept.path.pose(at)?.inverse();
                let q = m.point(p);
                let nearest = ctx.swept.tool.nearest(q,4.*ctx.tol)
                    .ok_or_else(|| Unbuilt::failed("the contour event has no foot"))?;
                let g = j[0];
                let h = g[0].dhypot(g[1]);
                if h == 0. { continue }
                let d = g.map(|x| x/h*ctx.tol);
                out.push(([uv[0]-d[0],uv[1]-d[1]],[uv[0]+d[0],uv[1]+d[1]],Burial {at,nearest,depth:nearest.signed}));
            }
        }
    }
    Ok(Some(out))
}

/// Bracket changes along the actual trims too. A rectangular chart
/// may extend a long way past a trimmed face. Its box events alone
/// would then be on the wrong side of a hole or a seam.
pub(super) fn trims(ctx: &Tracing,f: (usize,usize),eps: f64,samples: usize,limits: &[super::super::arranged::Meeting])
    -> Result<Vec<Step>,Unbuilt> {
    let mut state = Depth::default();
    let mut out = Vec::new();
    let (k,fi) = f;
    let body = &ctx.candidates[k];
    let face = &body.faces()[fi];
    let frame = ctx.frame(f);
    let depth = |state: &mut Depth,uv| ctx.depth(state,f,uv,eps,samples)
        .map(|x| x.filter(|b| b.depth < -eps));
    let mut walk = |out: &mut Vec<Step>,rail: bool,[l,h]: [f64;2],at: &dyn Fn(f64) -> Uv| -> Result<(),Unbuilt> {
        let mut from = l;
        let mut first = depth(&mut state,at(l))?;
        let fan = rail && matches!((ctx.own)(k,fi),Some(Partner::Fan {..}));
        if fan {
            if first.is_some() { transverse(ctx,f,at(l),eps,out)? }
        }
        let mut lowest = first.map(|w| (at(l),w));
        // Walk the trim in order, keeping the foot between spans.
        // These additional brackets are hints for the exact solver.
        for i in 1..=16 {
            let to = if i == 16 { h } else { l+(h-l)*i as f64/16. };
            let last = depth(&mut state,at(to))?;
            if fan {
                if i == 16 {
                    if last.is_some() { transverse(ctx,f,at(to),eps,out)? }
                }
                if let Some(w) = last {
                    if lowest.is_none_or(|(_,old)| w.depth < old.depth) { lowest = Some((at(to),w)) }
                }
                if last.is_none() || i == 16 {
                    // A wall can return across its own rail. The
                    // along-rail zero then lies on the trivial branch.
                    // Follow the competing foot from inside that
                    // interval transversely to the regular branch.
                    if let Some((uv,_)) = lowest.take() { transverse(ctx,f,uv,eps,out)? }
                }
            }
            if first.is_some() != last.is_some() {
                let (mut a,mut b) = if first.is_some() { (from,to) } else { (to,from) };
                let mut held = first.or(last);
                for _ in 0..10 {
                    let m = 0.5*(a+b);
                    state.seed(held);
                    if let Some(w) = depth(&mut state,at(m))? { held = Some(w); a = m } else { b = m }
                }
                if let Some(w) = held {
                    out.extend(landed_seed(ctx,f,[at(a),at(b)],&w,frame.0));
                }
            }
            from = to;
            first = last;
        }
        Ok(())
    };
    for co in face.loops.iter().flatten() {
        let edge = &body.edges()[co.edge.index()];
        walk(&mut out,false,edge.t,&|t| co.pcurve.at(t,edge,&face.surface,body.vertices()))?;
    }
    // The ends of a fan's active interval and a wall's folds lie
    // inside the rectangular chart. Read their images as trims too.
    for m in limits {
        for (u,image) in m.uses.iter().enumerate() {
            if image.face != f || !(m.side || matches!(image.image,super::super::arranged::Image::Samples(_))) { continue }
            walk(&mut out,true,image.span,&|t| m.uv(u,t,ctx.candidates))?;
            if let Some(Partner::Fan {chain}) = (ctx.own)(k,fi) {
                for t in image.span {
                    let uv = m.uv(u,t,ctx.candidates);
                    out.extend(leaving_rim(ctx,f,chain,uv));
                }
            }
        }
    }
    Ok(out)
}

/// A yes/no depth query can return the first buried instant. The
/// contact equation needs the stationary foot of the competing wall.
fn transverse(ctx: &Tracing,f: (usize,usize),uv: Uv,eps: f64,out: &mut Vec<Step>) -> Result<(),Unbuilt> {
    let a = &ctx.candidates[f.0].faces()[f.1].surface;
    let Some(b) = ctx.swept.buried(a.point(uv),eps)
        .map_err(|e| Unbuilt::failed(format!("rail depth on {f:?} at {uv:?}: {e:?}")))? else { return Ok(()) };
    let (read,roll) = (ctx.read,ctx.roll);
    let inside = ctx.frame(f).0;
    let mine = (ctx.own)(f.0,f.1);
    for (w,foot) in witnesses_of(&b,read,roll) {
        if matches!(w,Witness::End {..}) { continue }
        let eqs = Eqs {tool:read.brep,path:ctx.swept.path,a,w,roll};
        let mut z = uv.to_vec();
        z.extend(foot);
        if trivial(mine,w,&z,read,roll) { continue }
        for axis in [[0.,1.],[1.,0.]] {
            let held = |p: &[f64]| {
                let mut row = vec![0.;p.len()];
                row[..2].copy_from_slice(&axis);
                vec![((p[0]-uv[0])*axis[0]+(p[1]-uv[1])*axis[1],row)]
            };
            let Some((z,x)) = pull(&eqs,z.clone(),ctx.tol,&held)
                .or_else(|| pull_reduced(&eqs,&z,ctx.tol,Some((uv,axis)))) else { continue };
            if within(&eqs,&z,inside,read).is_some() || trivial(mine,w,&z,read,roll) { continue }
            out.push(Step {w,z,x});
        }
    }
    Ok(())
}

/// A fan meets a posed side along the entire edge. The other
/// branch leaves the rim at a zero of the side's normal velocity.
/// Each rail ending on the rim supplies that root. Take a section
/// just past the trivial branch and solve for its nontrivial foot.
fn leaving_rim(ctx: &Tracing,f: (usize,usize),chain: usize,[u,t]: Uv) -> Vec<Step> {
    let read = ctx.read;
    let roll = ctx.roll;
    let Some(i) = roll.iter().position(|&end| (end-t).abs() <= ctx.tol) else { return vec![] };
    let end = roll[i];
    let s = end+2.*TRIVIAL*(roll[1-i]-end);
    let edges = &read.chains[chain].edges;
    let x = u*edges.len() as f64;
    let at = super::super::smooth::Along::of(x,edges.len());
    let edge = edges[at.at].0;
    let p = read.chain_at(chain,x);
    let a = &ctx.candidates[f.0].faces()[f.1].surface;
    let inside = ctx.frame(f).0;
    read.sides[edge].into_iter().flatten().filter_map(|face| {
        let w = Witness::End {face,end};
        let eqs = Eqs {tool:read.brep,path:ctx.swept.path,a,w,roll};
        let uv = read.located.uv(face,p);
        let z = [u,s,uv[0],uv[1]];
        let (z,x) = pull_reduced(&eqs,&z,ctx.tol,Some(([u,s],[0.,1.])))?;
        if within(&eqs,&z,inside,read).is_some() || (z[0]-u).abs()*edges.len() as f64 > 0.5 { return None }
        Some(Step {w,z,x})
    }).collect()
}

/// A section normal to the axis of a complete turn of a convex
/// prism is a disc if the prism contains the axis. Its outer vertex
/// traces the circle. A coaxial drum has the same section at any roll.
pub(super) fn axial(ctx: &Tracing,f: (usize,usize)) -> Option<Vec<Cut>> {
    use crate::geom::{Curve,Frame};
    use std::f64::consts::TAU;
    let screw = ctx.swept.path.screw().filter(|s| s.is_turn())?;
    let sheet = &ctx.candidates[f.0].faces()[f.1].surface;
    let Surface::Plane(g) = sheet else { return None };
    let n = screw.axis;
    if norm(crate::util::space::cross(n,g.z)) > 1e-13 { return None }
    let h = screw.height(g.o);
    let o = add(screw.origin,scale(n,h));
    let tool = ctx.read.brep;
    let mut drum = None;
    let mut ends = [None,None];
    for (i,face) in tool.faces().iter().enumerate() {
        let sign = if face.reversed { -1. } else { 1. };
        match &face.surface {
            Surface::Cylinder(frame,r) if crate::geom::about_axis(frame,screw.origin,n,ctx.tol) => {
                if sign < 0. || drum.is_some_and(|(_,s)| s != *r) { return None }
                drum = Some((i,*r));
            }
            Surface::Plane(frame) => {
                let d = dot(n,frame.z)*sign;
                if d.abs() > 1.-1e-14 {
                    let k = usize::from(d > 0.);
                    let z = screw.height(frame.o);
                    if ends[k].is_some_and(|q| q != z) { return None }
                    ends[k] = Some(z);
                } else if d.abs() > 1e-14 || dot(sub(o,frame.o),frame.z)*sign > ctx.tol ||
                    tool.vertices().iter().any(|v| dot(sub(v.point(),frame.o),frame.z)*sign > ctx.tol) {
                    return None
                }
            }
            _ => return None,
        }
    }
    if h <= ends[0]?+ctx.tol || h >= ends[1]?-ctx.tol { return Some(Vec::new()) }
    let [a,b] = ctx.roll;
    let (r,partner,x,rate) = if let Some((face,r)) = drum {
        if tool.faces().iter().any(|f| matches!(&f.surface,Surface::Plane(g) if dot(g.z,n).abs()<0.5)) { return None }
        (r,Partner::Wall {group:ctx.read.of_face[face].0},g.x,0.)
    } else {
        if (b-a).abs()*screw.ratio.abs() < TAU { return None }
        let far = tool.vertices().iter().map(|v| screw.radius(v.point())).fold(0.,f64::max);
        let (edge,e) = tool.edges().iter().enumerate().find(|(_,e)| {
            let [p,q] = e.v.map(|i| tool.vertex(i).point());
            matches!(e.curve,EdgeCurve::Curve(Curve::Line {..})) &&
            (screw.radius(p)-far).abs() <= ctx.tol && (screw.radius(q)-far).abs() <= ctx.tol &&
            norm(crate::util::space::cross(sub(p,q),n)) <= ctx.tol &&
            (screw.height(p)-h)*(screw.height(q)-h) < 0.
        })?;
        let y = ctx.swept.path.pose(a).ok()?.point(tool.vertex(e.v[0]).point());
        let x = sub(y,add(screw.origin,scale(n,screw.height(y))));
        (far,Partner::Fan {chain:ctx.read.of_edge[edge]?.0},normalised(x)?,(b-a).signum()/screw.ratio.abs())
    };
    // Only use the whole-circle reduction if the entire disc fits
    // within the trimmed face, including its holes.
    if ctx.located[f.0].face_place(f.1,o) != Place::In ||
        ctx.candidates[f.0].faces()[f.1].loops.iter().flatten().any(|c|
            ctx.located[f.0].nearest(c.edge.raw(),o).1 <= r+ctx.tol) { return None }
    let axis = if rate*screw.ratio < 0. { scale(n,-1.) } else { n };
    let curve = Curve::Circle(Frame::new(o,axis,x),r);
    let ts: Vec<_> = (0..=64).map(|i| TAU*i as f64/64.).collect();
    let pts: Vec<_> = ts.iter().map(|&t| curve.point(t)).collect();
    let uv = pts.iter().map(|&p| sheet.inverse(p)).collect();
    let instants = ts.iter().map(|&t| a+t*rate).collect();
    let faced = pts.iter().map(|&p| drum.map(|(face,_)| tool.faces()[face].surface.inverse(p))).collect();
    Some(vec![Cut {sheet:f,partner,pts,uv,instants,faced,closed:true,curve:Some(curve),ends:[End::Closed;2]}])
}
