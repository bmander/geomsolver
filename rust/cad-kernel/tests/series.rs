//! **Truncated Taylor series and the curves', surfaces' and motions' points read in them**
//! (`util::taylor`, `jets`, #1121 §1): what a certificate reads past first derivatives. In floats a
//! series is a truncated ring — a quotient times its divisor, a root squared, a sine and cosine's
//! squares summed give back what they were made of, coefficient by coefficient — and its
//! coefficients are the derivatives over their factorials, against closed forms. In intervals,
//! each kind's series over a box holds, at points across the box, its point, its first partials
//! (the kind's own `d1`) and its second (`d1` differenced); a motion's pose and body twist in series
//! hold the trajectory's own.
use cad_kernel::geom::{Curve,Frame,Surface};
use cad_kernel::jets::{self,J,J3};
use cad_kernel::nurbs::{BSpline,Net};
use cad_kernel::trajectory::{Screw,Trajectory,Twist};
use cad_kernel::util::interval::{Iv,Num};
use cad_kernel::util::taylor::Tay;
use std::sync::Arc;

type T = Tay<f64>;

/// Every coefficient of `a` within `tol` of `b`'s.
fn alike(a: &T,b: &T,tol: f64,what: &str) {
    for i in 0..20 { assert!((a.c[i]-b.c[i]).abs() <= tol,"{what}: coefficient {i}, {} against {}",a.c[i],b.c[i]) }
}

/// **A series is a truncated ring**: `(a / b) b = a`, `√b √b = b`, `sin² + cos² = 1`, to the
/// rounding, in every coefficient.
#[test]
fn a_series_is_a_truncated_ring() {
    let (x,y,z) = (T::var(0,0.3),T::var(1,-0.4),T::var(2,1.1));
    let a = x*y+z*z*x-y.scaled(2.)+T::of(0.7);
    let b = x*x+y*z+T::of(2.5)+z.scaled(0.3);
    alike(&((a/b)*b),&a,1e-14,"a quotient times its divisor");
    let r = b.sqrt();
    alike(&(r*r),&b,1e-14,"a root squared");
    let (s,c) = (a*b).sin_cos();
    alike(&(s*s+c*c),&T::of(1.),1e-14,"a sine and cosine's squares summed");
}

/// **A series' coefficients are the derivatives over their factorials**: `sin(x y)` at a point,
/// against its closed form to the third order.
#[test]
fn a_series_coefficients_are_its_derivatives() {
    let (x0,y0) = (0.7,-1.3);
    let (s,_) = (T::var(0,x0)*T::var(1,y0)).sin_cos();
    let (p,q) = ((x0*y0).sin(),(x0*y0).cos());
    let want = [(0,p),(1,y0*q),(2,x0*q),(3,0.),(4,-y0*y0*p/2.),(5,q-x0*y0*p),(7,-x0*x0*p/2.),(10,-y0*y0*y0*q/6.),
        (11,(-2.*y0*p-x0*y0*y0*q)/2.)];
    for (i,v) in want { assert!((s.c[i]-v).abs() <= 1e-14,"coefficient {i}: {} against {v}",s.c[i]) }
}

/// Whether `x` lies within `iv`, widened by `slack`.
fn holds(iv: Iv,x: f64,slack: f64) -> bool { iv.lo()-slack <= x && x <= iv.hi()+slack }

/// **`f`'s series over the box `[u0, u1] × [v0, v1]` holds `f`'s point, first and second partials
/// at points across it** — `d1` the point and first partials in floats, the second differenced from
/// `d1` (to `1e-5` of the size of what they are).
pub fn encloses(what: &str,series: &dyn Fn(J,J) -> Option<J3>,d1: &dyn Fn(f64,f64) -> ([f64;3],[f64;3],[f64;3]),
    [[u0,u1],[v0,v1]]: [[f64;2];2]) {
    let s = series(J::var(0,Iv::new(u0,u1)),J::var(1,Iv::new(v0,v1))).unwrap_or_else(|| panic!("{what}: no series"));
    let h = 1e-5*((u1-u0).max(v1-v0));
    for i in 0..=4 { for j in 0..=4 {
        let (u,v) = (u0+(u1-u0)*i as f64/4.,v0+(v1-v0)*j as f64/4.);
        let (x,xu,xv) = d1(u,v);
        let (uu,uv,vv) = {
            let ((_,pu,pv),(_,mu,mv)) = (d1((u+h).min(u1),v),d1((u-h).max(u0),v));
            let du = (u+h).min(u1)-(u-h).max(u0);
            let ((_,_,qv),(_,_,nv)) = (d1(u,(v+h).min(v1)),d1(u,(v-h).max(v0)));
            let dv = (v+h).min(v1)-(v-h).max(v0);
            let d = |a: [f64;3],b: [f64;3],w: f64| -> [f64;3] { std::array::from_fn(|k| (a[k]-b[k])/w) };
            let _ = (mv,pv);
            (d(pu,mu,du),d(pv,mv,du),d(qv,nv,dv))
        };
        let size = (0..3).fold(0f64,|m,k| m.max(x[k].abs()).max(xu[k].abs()).max(xv[k].abs())).max(1.);
        for k in 0..3 {
            let tight = 1e-12*size;
            assert!(holds(s[k].c[0],x[k],tight),"{what}: the point's {k} at ({u}, {v}): {} not in {:?}",x[k],s[k].c[0]);
            assert!(holds(s[k].c[1],xu[k],tight),"{what}: ∂u {k} at ({u}, {v}): {} not in {:?}",xu[k],s[k].c[1]);
            assert!(holds(s[k].c[2],xv[k],tight),"{what}: ∂v {k} at ({u}, {v}): {} not in {:?}",xv[k],s[k].c[2]);
            let loose = 1e-5*size;
            assert!(holds(s[k].c[4].times(2.),uu[k],loose),"{what}: ∂uu {k} at ({u}, {v}): {} not in {:?}",uu[k],s[k].c[4].times(2.));
            assert!(holds(s[k].c[5],uv[k],loose),"{what}: ∂uv {k} at ({u}, {v}): {} not in {:?}",uv[k],s[k].c[5]);
            assert!(holds(s[k].c[7].times(2.),vv[k],loose),"{what}: ∂vv {k} at ({u}, {v}): {} not in {:?}",vv[k],s[k].c[7].times(2.));
        }
    } }
}

/// A frame tipped off the axes, its origin off the origin.
fn tipped() -> Frame { Frame::about([1.,-2.,0.5],[0.3,0.4,0.866]) }

/// **A surface's series holds it, kind by kind**: a cone, a torus, a sphere, a rational spline
/// sheet across its inner knots, a surface of revolution of a rational spline, and one of them
/// mapped (`Surface::Affine`'s preimage read), each over boxes of three sizes.
#[test]
fn a_surfaces_series_holds_it() {
    let sheet = Net::of(2,2,vec![0.,0.,0.,0.5,1.,1.,1.],vec![0.,0.,0.,1.,1.,1.],
        (0..4).map(|i| (0..3).map(|j| [i as f64,j as f64,((i*j) as f64*0.7).sin()]).collect()).collect(),
        Some((0..4).map(|i| (0..3).map(|j| 1.+0.2*((i+j)%2) as f64).collect()).collect()));
    let meridian = Curve::BSpline(Arc::new(BSpline::rational(2,vec![0.,0.,0.,1.,1.,1.],vec![[2.,0.,0.],[3.,0.,1.],[2.,0.,2.]],
        vec![1.,0.7,1.]).unwrap()));
    let turn = [0.,std::f64::consts::TAU];
    let surfaces = [("a cone",Surface::Cone(tipped(),2.,0.3),[turn,[-1.,1.]]),("a torus",Surface::Torus(tipped(),5.,1.5),[turn,turn]),
        ("a sphere",Surface::Sphere(tipped(),3.),[turn,[-1.5,1.5]]),("a spline sheet",Surface::BSpline(tipped(),Arc::new(sheet)),[[0.,1.],[0.,1.]]),
        ("a surface of revolution",Surface::Revolution(tipped(),Arc::new(meridian)),[turn,[0.,1.]])];
    for (what,s,[[a,b],[c,d]]) in &surfaces {
        let ([a,b],[c,d]) = ([*a,*b],[*c,*d]);
        for f in [0.5,0.1,0.01] {
            let (mu,mv) = (a+(b-a)*0.37,c+(d-c)*0.41);
            let (hu,hv) = (0.5*f*(b-a).min(2.),0.5*f*(d-c).min(2.));
            let bx = [[(mu-hu).max(a),(mu+hu).min(b)],[(mv-hv).max(c),(mv+hv).min(d)]];
            encloses(what,&|u,v| jets::surface(s,u,v),&|u,v| s.d1([u,v]),bx);
        }
    }
}

/// **A motion's pose and body twist in series hold the trajectory's own**: the worm turned in mesh
/// with its gear (one twist seen from another), a screw placed, over stretches of the roll of three
/// widths — the pose at points across it, and `Twist::body` of its motion there.
#[test]
fn a_motions_series_holds_it() {
    let worm = Trajectory::Twist(Screw {origin:[0.,30.,6.],axis:[1.,0.,0.],ratio:1.,advance:0.});
    let gear = Trajectory::Twist(Screw {origin:[0.;3],axis:[0.,0.,1.],ratio:1./30.,advance:0.});
    let mesh = Trajectory::Relative {source:Box::new(worm),observer:Box::new(gear)};
    let screw = Screw {origin:[1.,2.,3.],axis:[0.6,0.,0.8],ratio:0.7,advance:2.};
    let placed = Trajectory::Placed {twist:screw,at:cad_kernel::trajectory::Pose {r:[[0.,-1.,0.],[1.,0.,0.],[0.,0.,1.]],p:[4.,5.,6.]}};
    for (what,path) in [("in mesh",&mesh),("a screw placed",&placed)] {
        for (s0,s1) in [(0.,0.3),(1.,1.01),(-2.,4.)] {
            let s = J::var(2,Iv::new(s0,s1));
            let pose = jets::motion(path,s).unwrap_or_else(|| panic!("{what}: no series"));
            let (omega,v0) = jets::body(&pose,2);
            for i in 0..=8 {
                let t = s0+(s1-s0)*i as f64/8.;
                let m = path.at(t).unwrap();
                let p = path.pose(t).unwrap();
                let w: Twist = Twist::body(m);
                for k in 0..3 {
                    assert!(holds(pose.1[k].c[0],p.p[k],1e-12),"{what}: the pose's place at {t}");
                    for j in 0..3 { assert!(holds(pose.0[k][j].c[0],p.r[k][j],1e-12),"{what}: the pose's turn at {t}") }
                    assert!(holds(omega[k].c[0],w.omega[k],1e-12),"{what}: ω at {t}: {} not in {:?}",w.omega[k],omega[k].c[0]);
                    assert!(holds(v0[k].c[0],w.v0[k],1e-10),"{what}: v₀ at {t}: {} not in {:?}",w.v0[k],v0[k].c[0]);
                }
            }
        }
    }
}
