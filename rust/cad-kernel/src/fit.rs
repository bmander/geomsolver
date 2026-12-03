//! **A face's surface as a B-spline net**, exact or fitted (#1079: a fit, not a file's): a sheet
//! as its own, a loft's (`blend_net`), a tube's (`tube_net`) and a family wall's (`family_net`)
//! as the net fitted to it within `FIT`, and an affine image as its preimage's exact net over the
//! parameters its face reaches, its poles mapped (`face_net`, `OnNet`). What the STEP writer
//! writes such a face as (`step::face_nets`), and what a grown face is put on (`offset`).
#[allow(unused_imports)]
use crate::util::fmath::Det;
use super::geom::{Curve,Frame,Surface};
use std::sync::Arc;
use super::topo::Brep;
use crate::util::space::{add,scale};

/// How near its exact surface or curve a loft's face or rail is written (millimetres): the file
/// carries a B-spline fitted within this, its parameters the exact geometry's.
pub const FIT: f64 = 1e-6;

/// A loft face's B-spline, fitted within `FIT`: cubic across the section, and cubic along the guide
/// where it turns or linear where it runs straight (a blend carried along a line is linear in `v`).
/// A screw a cubic net cannot follow within `FIT` at the fit's cap (a section carried round many
/// turns, #243 L6) is fitted quintic along it, as a face family's wall is. Refused where no net
/// the fit may grow to comes within `FIT`, rather than written further off. With how far the net
/// was measured off the face.
pub fn blend_net(b: &super::geom::Blend) -> Result<(super::nurbs::Net,f64),String> {
    let (dv,nv) = match b.carry {
        super::geom::Carry::Line {..} => (1,1),
        // a quarter of a turn a span to start with, as a helix wants
        super::geom::Carry::Screw {angle,..} => (3,((angle.abs()/std::f64::consts::FRAC_PI_2).ceil() as usize).max(4)),
    };
    let f = |u,v| b.d1([u,v]).0;
    // (a traced rail as any smooth rail, #1034: its parameter runs evenly along it, so no net
    // breaks at its points, as one did while its pace stepped at each)
    let fit = |dv: usize| super::nurbs::fit_net(&f,3,dv,8,nv,FIT);
    let fitted = match fit(dv) {
        Some((_,err)) if err > FIT && dv == 3 => fit(5),
        other => other,
    };
    match fitted {
        Some((net,err)) if err <= FIT => Ok((net,err)),
        Some((_,err)) => Err(format!("a loft face is fitted no nearer than {err:.3e} mm to its surface, past the file's {FIT:e}")),
        None => Err("a loft face could not be fitted (its surface is degenerate)".into()),
    }
}

/// **A tube's face as the file writes it** (#1076): the standard has no pipe about a curve, and a
/// tube about an ellipse is no rational surface (its rims are the ellipse's parallels), so the net
/// through it over the face's parameter box `at` (its whole turn each way where none is given),
/// fitted within `FIT` as a loft face is, cubic each way, its parameters the tube's — the face's
/// pcurves read on it as on the tube. With how far the net was measured off the tube.
pub fn tube_net(s: &Surface,at: Option<[[f64;2];2]>) -> Result<(super::nurbs::Net,f64),String> {
    let [[u0,u1],[v0,v1]] = at.or_else(|| super::query::domain(s)).ok_or("a tube about a curve of no bounded stretch")?;
    let f = |u: f64,v: f64| s.point([u0+(u1-u0)*u,v0+(v1-v0)*v]);
    match super::nurbs::fit_net(&f,3,3,8,8,FIT) {
        Some((mut net,err)) if err <= FIT => {
            for k in &mut net.uknots { *k = u0+(u1-u0)**k; }
            for k in &mut net.vknots { *k = v0+(v1-v0)**k; }
            Ok((net,err))
        }
        Some((_,err)) => Err(format!("a tube's face is fitted no nearer than {err:.3e} mm to its surface, past the file's {FIT:e}")),
        None => Err("a tube's face could not be fitted (its surface is degenerate)".into()),
    }
}

/// A face family's wall as the file writes it (#243 L2): the net through it fitted within `FIT` as
/// a loft face is — cubic along its edge, quintic along the family, whose rails may wind many
/// times (a cubic through a twisted wall's 512 rows of a three-and-a-half-turn auger misses by
/// 1e-6) — its `v` the family's running number over its interval. With how far the net was
/// measured off the wall.
pub(crate) fn family_net(w: &super::family::Sheet) -> Result<(super::nurbs::Net,f64),String> {
    let [a,b] = w.span();
    let pieces = w.stations.spans.len().clamp(4,64);
    let err = match super::nurbs::fit_net(&|u,v| w.d1([u,a+(b-a)*v]).0,3,5,8,pieces,FIT) {
        Some((mut net,err)) if err <= FIT => {
            for k in &mut net.vknots { *k = a+(b-a)**k; }
            return Ok((net,err))
        }
        Some((_,err)) => err,
        None => return Err("a face family's wall could not be fitted (its surface is degenerate)".into()),
    };
    // (a wall whose stations' polynomials meet at an angle, its piece by piece)
    if let Some(fit) = family_pieces(w).filter(|f| f.1 <= FIT) { return Ok(fit) }
    Err(format!("a face family's wall is fitted no nearer than {err:.3e} mm to its surface, past the file's {FIT:e}"))
}

/// **A face family's wall fitted piece by piece** of its stations (#993 stage 1): each piece's
/// numbers are a polynomial of the running number through its six stations, and two pieces meet
/// only in value, so where the wall turns at a joint no net smooth across it comes within `FIT`
/// (`lofts/pipe.sv`'s tube along a path of straight runs and arcs, 1.7e-2 mm at the fit's cap of
/// 512 rows). Each piece is fitted over its own stretch on one grid along the edge, and the nets
/// joined at its ends with a knot of the degree's multiplicity (the joint's row, the same points
/// interpolated the same way, is each net's end), the grid doubled each way it misses by more than
/// `FIT` (along the edge, or along the family: a tube's round wall needs its columns, never its
/// rows, which doubled alike wrote 7233 rows of 129 for a ball's ring along a spline ellipse, 381
/// MB) until every piece is within it or past 1024 columns and 64 rows a piece. With the most any
/// piece misses by.
fn family_pieces(w: &super::family::Sheet) -> Option<(super::nurbs::Net,f64)> {
    use super::nurbs::{fit_net_each,Net};
    let spans = &w.stations.spans;
    let (mut nu,mut nv) = (8,5);
    loop {
        let mut joined: Option<Net> = None;
        let (mut most_u,mut most_v) = (0f64,0f64);
        for (j,sp) in spans.iter().enumerate() {
            // (each piece from where the last one ended, so the joint is one number)
            let a = if j == 0 { sp[0] } else { spans[j-1][1] };
            let (mut net,eu,ev) = fit_net_each(&|u,v| w.d1([u,a+(sp[1]-a)*v]).0,3,5,nu,nv,f64::INFINITY)?;
            (most_u,most_v) = (most_u.max(eu),most_v.max(ev));
            for k in &mut net.vknots { *k = a+(sp[1]-a)**k; }
            joined = Some(match joined {
                None => net,
                Some(mut all) => {
                    if all.du != net.du || all.dv != net.dv || all.uknots != net.uknots { return None }
                    let p = all.dv;
                    all.vknots.pop();
                    all.vknots.extend_from_slice(&net.vknots[p+1..]);
                    for (col,more) in all.poles.iter_mut().zip(&net.poles) { col.extend_from_slice(&more[1..]); }
                    all
                }
            });
        }
        let most = most_u.max(most_v);
        let (grow_u,grow_v) = (most_u > FIT && nu < 1024,most_v > FIT && nv < 64);
        if most <= FIT || !grow_u && !grow_v { return joined.map(|n| (n,most)) }
        if grow_u { nu = (2*nu).min(1024); }
        if grow_v { nv = (2*nv).min(64); }
    }
}

/// **A face STEP writes as a B-spline net** (`face_net`): a sheet as its own, a loft's or a family
/// wall's as the net fitted to it, and an affine image (STEP has no image of a surface) as its
/// preimage's exact net over the parameters the face reaches, its poles mapped. How the face's
/// parameters land on the net's: an angle at `nurbs::arc_parameter` over the turn it was built on,
/// anything else as it is (`plain` where both are).
#[derive(Clone)]
pub struct OnNet { pub net: Arc<super::nurbs::Net>,arcs: [Option<[f64;2]>;2],pub surface: Surface,
    /// How far the net stands off the face's own surface (millimetres): its fit's measured miss
    /// for a loft's or a family wall's, nought for an exact one.
    pub fit: f64 }

impl OnNet {
    /// The net's parameters of the face's `uv`, and their rates along the face's own.
    pub fn uv(&self,uv: super::geom::Uv) -> ([f64;2],[f64;2]) {
        let at = |k: usize| match self.arcs[k] { Some(span) => super::nurbs::arc_parameter(span,uv[k]),None => (uv[k],1.) };
        let ((s,ds),(t,dt)) = (at(0),at(1));
        ([s,t],[ds,dt])
    }
    /// Whether the net's parameters are the face's own.
    pub(crate) fn plain(&self) -> bool { self.arcs == [None,None] }
}

/// Face `fi`'s net where STEP writes it as one (`OnNet`), else none (an analytic surface or a swept
/// curve, written as itself); refused where a loft's or a family's net cannot be fitted, or an
/// affine image's preimage has no net (a revolution or an extrusion of anything but a spline).
pub fn face_net(b: &Brep,fi: usize) -> Option<Result<OnNet,String>> {
    use super::nurbs::{arc,Net};
    use std::f64::consts::FRAC_PI_2;
    let f = &b.faces[fi];
    let net = |n: Result<(Net,f64),String>,arcs: [Option<[f64;2]>;2],frame: Frame| n.map(|(n,fit)| {
        let net = Arc::new(n);
        OnNet {surface:Surface::BSpline(frame,net.clone()),net,arcs,fit}
    });
    let m = match &f.surface {
        // **a sheet's face written on its own stretch of the net** (#1013): the net cut to the face's
        // parameter box grown by a sixteenth (`Net::segment`, which keeps the parameters, so its
        // pcurves are the face's still): a surface of its own, a fraction of the net. Every face on
        // one sheet wrote the whole net: a swept sheet's is some 55 MB, and the crossed tori's
        // union was a 2.4 GB file no reader could measure. The faces on one net that share no edge
        // are written on one stretch of it (`face_nets`, which the writer reads): an edge between
        // two of them on two layers of it (a sheet's double curve) has a pcurve on each, and only
        // their surfaces tell a reader which is whose
        Surface::BSpline(g,n) => return Some(Ok(stretch(*g,n,stretch_box(b,fi)))),
        Surface::Blend(g,bl) => return Some(net(blend_net(bl),[None,None],*g)),
        Surface::Family(g,w) => return Some(net(family_net(w),[None,None],*g)),
        Surface::Tube(g,..) => return Some(net(tube_net(&f.surface,stretch_box(b,fi)),[None,None],*g)),
        Surface::Affine(m) => m,
        _ => return None,
    };
    let [ur,vr] = super::boolean::parameters(b,fi,true);
    let mapped = |n: Net| super::affine::net_mapped(&n,&|p| m.map.point(p));
    let stretch = m.map.stretches().into_iter().fold(0.,f64::max);
    // each of a whole turn's poles `c` (`nurbs::arc` over the face's `u`) by each of a meridian's
    // `(ρ, z)` in the preimage's frame `g`, weights the products, poles carried by the map
    let turned = |g: &Frame,meridian: &[[f64;2]],mw: &[f64],vknots: Vec<f64>,dv: usize| -> Net {
        let round = arc(&Frame::WORLD,1.,ur);
        let wu = round.weights.as_ref().expect("an arc is rational");
        let poles = round.poles.iter().map(|c| meridian.iter().map(|&[rho,z]| m.map.point(g.at([rho*c[0],rho*c[1],z]))).collect()).collect();
        let weights = wu.iter().map(|&a| mw.iter().map(|&b| a*b).collect()).collect();
        Net {du:2,dv,uknots:round.knots.clone(),vknots,poles,weights:Some(weights)}
    };
    let built = match m.of {
        // a tube's circle of radius `r` about `big` out from the axis, over the face's `v` (a
        // sphere's, about none, held to its poles)
        Surface::Sphere(..) | Surface::Torus(..) => {
            let (g,big,r,span) = match m.of {
                Surface::Sphere(g,r) => (g,0.,r,[vr[0].max(-FRAC_PI_2),vr[1].min(FRAC_PI_2)]),
                Surface::Torus(g,big,r) => (g,big,r,vr),
                _ => unreachable!(),
            };
            let a = arc(&Frame::WORLD,1.,span);
            let mut meridian: Vec<[f64;2]> = a.poles.iter().map(|p| [big+r*p[0],r*p[1]]).collect();
            // a sphere's meridian ending at a pole ends on the axis, exactly: its row of the net one
            // point (`r cos(π/2)` is not nought), which a sheet's normal beside a pole is read by
            // (`enclose::pole_normal`). Here, not in `nurbs::arc`: the STEP reader's nets of a
            // revolution are read at their poles otherwise, and a row collapsed exactly there
            // turned a spheroid's cut face's bound to winding no period once
            // (`step_kinds::a_face_on_a_sheet_covering_its_points_twice_is_the_one_the_solid_needs`)
            if let Surface::Sphere(..) = m.of {
                let last = meridian.len()-1;
                for (k,end) in [(0,span[0]),(last,span[1])] {
                    if end.abs() == FRAC_PI_2 { meridian[k] = [0.,r*end.signum()]; }
                }
            }
            Ok((turned(&g,&meridian,a.weights.as_ref().expect("an arc is rational"),a.knots.clone(),2),[Some(ur),Some(span)],0.))
        }
        // a cone's generator over the face's `v` (a cylinder's, of no half-angle)
        Surface::Cylinder(..) | Surface::Cone(..) => {
            let (g,r,h) = match m.of { Surface::Cylinder(g,r) => (g,r,0.),Surface::Cone(g,r,h) => (g,r,h),_ => unreachable!() };
            let (s,c) = h.dsin_cos();
            let ends = vr.map(|v| [r+v*s,v*c]);
            Ok((turned(&g,&ends,&[1.,1.],vec![vr[0],vr[0],vr[1],vr[1]],1),[Some(ur),None],0.))
        }
        Surface::Revolution(g,ref c) => match &**c {
            Curve::BSpline(bs) => {
                let q: Vec<[f64;2]> = bs.poles.iter().map(|&p| { let l = g.local(p); [l[0],l[2]] }).collect();
                let w = bs.weights.clone().unwrap_or_else(|| vec![1.;q.len()]);
                Ok((turned(&g,&q,&w,bs.knots.clone(),bs.degree),[Some(ur),None],0.))
            }
            ref other => Err(format!("an affine image of a revolution of a {} has no net to write",other.kind())),
        },
        Surface::Extrusion(g,ref c) => match &**c {
            Curve::BSpline(bs) => {
                let poles = bs.poles.iter().map(|&p| vr.iter().map(|&v| m.map.point(add(p,scale(g.z,v)))).collect()).collect();
                let weights = bs.weights.as_ref().map(|w| w.iter().map(|&w| vec![w,w]).collect());
                Ok((Net {du:bs.degree,dv:1,uknots:bs.knots.clone(),vknots:vec![vr[0],vr[0],vr[1],vr[1]],poles,weights},[None,None],0.))
            }
            ref other => Err(format!("an affine image of an extrusion of a {} has no net to write",other.kind())),
        },
        // (a fitted net's miss carried by the map's greatest stretch)
        Surface::Blend(_,ref bl) => blend_net(bl).map(|(n,e)| (mapped(n),[None,None],e*stretch)),
        Surface::Family(_,ref w) => family_net(w).map(|(n,e)| (mapped(n),[None,None],e*stretch)),
        Surface::Tube(..) => tube_net(&m.of,Some([ur,vr])).map(|(n,e)| (mapped(n),[None,None],e*stretch)),
        ref other => Err(format!("an affine image of a {} has no net to write",other.kind())),
    };
    Some(built.and_then(|(n,arcs,fit)| net(Ok((n,fit)),arcs,m.frame)))
}

/// A sheet face's stretch of its net: its parameters' box grown by a sixteenth
/// (`boolean::parameters`), none where that is no box.
pub(crate) fn stretch_box(b: &Brep,fi: usize) -> Option<[[f64;2];2]> {
    let [u,v] = super::boolean::parameters(b,fi,true);
    (u[1] > u[0] && v[1] > v[0]).then_some([u,v])
}

/// The net `n` on frame `g` written over the box `at` (`Net::segment`, which keeps the parameters,
/// so the faces' pcurves are still theirs), or whole where no box is given or it reaches past the
/// net both ways. A box reaching within a rounding of the domain's end (a part in 10⁹ of it)
/// reaches the end: a net fitted over the box its face was read to then, and read to again over
/// edges read anew, is cut no sliver of a span short of its end (#1034: the drill's flute, a knot
/// 1.5e-11 inside it).
pub(crate) fn stretch(g: Frame,n: &Arc<super::nurbs::Net>,at: Option<[[f64;2];2]>) -> OnNet {
    let [du,dv] = n.domain();
    let reach = |r: [f64;2],d: [f64;2]| {
        let slack = 1e-9*(d[1]-d[0]);
        [if r[0] <= d[0]+slack { d[0] } else { r[0] },if r[1] >= d[1]-slack { d[1] } else { r[1] }]
    };
    let within = |r: [f64;2],d: [f64;2]| r[0] > d[0] || r[1] < d[1];
    match at.map(|[u,v]| [reach(u,du),reach(v,dv)]) {
        Some([u,v]) if within(u,du) || within(v,dv) => {
            let net = Arc::new(n.segment(u,v));
            OnNet {surface:Surface::BSpline(g,net.clone()),net,arcs:[None,None],fit:0.}
        }
        _ => OnNet {net:n.clone(),arcs:[None,None],surface:Surface::BSpline(g,n.clone()),fit:0.},
    }
}

/// How many poles a net's stretch over the box `at` holds (whole where none), counted by its knots.
pub(crate) fn stretch_poles(n: &super::nurbs::Net,at: Option<[[f64;2];2]>) -> usize {
    let count = |knots: &[f64],p: usize,[lo,hi]: [f64;2],[a,b]: [f64;2]| {
        let (lo,hi) = (lo.max(a),hi.min(b));
        knots.iter().filter(|&&k| k > lo && k < hi).count()+p+1
    };
    let [du,dv] = n.domain();
    match at {
        Some([u,v]) => count(&n.uknots,n.du,u,du)*count(&n.vknots,n.dv,v,dv),
        None => n.poles.len()*n.poles[0].len(),
    }
}
