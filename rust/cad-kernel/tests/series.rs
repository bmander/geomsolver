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
use cad_kernel::util::model::Model;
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

/// **A product to an order is the product's coefficients to that order, and a series composed with
/// a map is its function read along the map** (`Tay::times_to`, `Tay::to`, `Tay::composed`): a
/// product summed only so far is the whole product cut there, to the bit; `f`'s series at a point,
/// read along a nilpotent map `d` of two variables, is `f` evaluated at the point moved by `d`, to
/// the rounding, in every coefficient to the third order.
#[test]
fn a_series_is_cut_to_an_order_and_composed_with_a_map() {
    let (x,y,z) = (T::var(0,0.3),T::var(1,-0.4),T::var(2,1.1));
    let a = (x*y).sin_cos().0+z*z*x-y.scaled(2.);
    let b = (x*x+y*z+T::of(2.5)).sqrt();
    for k in 0..=3 { assert_eq!(a.times_to(b,k),(a*b).to(k),"to the order {k}") }
    let f = |x: T,y: T,z: T| (x*y).sin_cos().0/(T::of(2.)+z*x)+(x*x+z).sqrt();
    let (x0,y0,z0) = (0.7,-0.2,1.3);
    let series = f(T::var(0,x0),T::var(1,y0),T::var(2,z0));
    let (p,q) = (T::var(0,0.),T::var(1,0.));
    let d = [p.scaled(0.5)+q*q.scaled(0.1),p-q+p*q,q.scaled(0.3)+p*p*p];
    let moved = f(d[0]+T::of(x0),d[1]+T::of(y0),d[2]+T::of(z0));
    alike(&series.composed(d),&moved,1e-14,"composed with the map");
}

/// **A model nought stays nought** (`Num::nought`): scaled or multiplied, it carries no radius, so a
/// series' nought coefficients are skipped as such.
#[test]
fn a_nought_model_stays_nought() {
    let (o,x) = (Model::of(0.),Model::var(0,0.7,0.1));
    assert!(o.times(3.).nought() && x.times(0.).nought() && (o*x).nought() && (x*o).nought() && (o+o).nought());
    assert!(!x.times(1e-300).nought());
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


/// The short formula for two screws has the same derivatives as
/// differentiating the relative pose, including translation and pitch.
#[test]
fn relative_screws_give_the_body_twist_and_both_rates() {
    let a = Trajectory::Twist(Screw {origin:[3.,-2.,6.],axis:[0.6,0.,0.8],ratio:1.2,advance:-1.});
    let b = Trajectory::Twist(Screw {origin:[-1.,2.,1.],axis:[0.,1.,0.],ratio:-0.2,advance:3.});
    let relative = Trajectory::Relative {source:Box::new(a.clone()),observer:Box::new(b)};
    for path in [a,relative] {
        for t in [-2.,0.,0.3,5.] {
            let s = T::var(2,t);
            let (w,v) = jets::twist(&path,t,2).unwrap();
            let (m,n) = jets::body(&jets::motion(&path,s).unwrap(),2);
            for (x,y) in w.into_iter().chain(v).zip(m.into_iter().chain(n)) {
                for k in 0..10 {
                    assert!((x.c[k]-y.c[k]).abs() <= 1e-12*(1.+y.c[k].abs()));
                }
            }
        }
    }
}

/// **A Taylor model holds its function, and its radius falls as the cube of the box**: a formula of
/// every operation a model has (products, a quotient, a root, a sine and cosine) read in models over
/// boxes of widths falling tenfold, held at points across each, its radius falling a hundredfold at
/// least each time; and a sum whose terms cancel read exactly, its coefficients the cancelled
/// quadratic's, where intervals read it near five times as wide.
#[test]
fn a_model_holds_its_function() {
    let f = |x: f64,y: f64| ((x*y).sin()+(x*x+2.).sqrt())/(1.5+y.cos()*x);
    let mut last = f64::INFINITY;
    for h in [0.1,0.01,0.001] {
        let (mx,my) = (0.7,-0.4);
        let (x,y) = (Model::var(0,mx,h),Model::var(1,my,h));
        let (s,_) = (x*y).sin_cos();
        let (_,cy) = y.sin_cos();
        let m = (s+(x*x+Model::of(2.)).sqrt())/(Model::of(1.5)+cy*x);
        assert!(m.bounded(),"bounded at {h}");
        for i in 0..=6 { for j in 0..=6 {
            let d = [-1.+i as f64/3.,-1.+j as f64/3.];
            let v = f(mx+h*d[0],my+h*d[1]);
            let at = m.at([d[0],d[1],0.]);
            assert!(at.lo() <= v && v <= at.hi(),"at {h}, {d:?}: {v} not in {at:?}");
        } }
        assert!(m.r <= last/100.,"the radius falls as the cube: {} after {last}",m.r);
        last = m.r;
    }
    // (x + y)² − x² − 2 x y is y²: exactly a model's, to the rounding
    let (x,y) = (Model::var(0,3.,0.5),Model::var(1,-2.,0.5));
    let m = (x+y)*(x+y)-x*x-(x*y).scaled(2.);
    // (y = −2 + y′/2 over the box: y² = 4 − 2 y′ + y′²/4)
    let want = [4.,0.,-2.,0.,0.,0.,0.,0.25,0.,0.];
    assert!((0..10).all(|i| (m.c[i]-want[i]).abs() <= 1e-12) && m.r <= 1e-12,"y² read {m:?}");
    let r = m.range();
    let (xi,yi) = (Iv::new(2.5,3.5),Iv::new(-2.5,-1.5));
    let wide = (xi+yi)*(xi+yi)-xi*xi-(xi*yi).times(2.);
    assert!(wide.hi()-wide.lo() > 4.*(r.hi()-r.lo()),"intervals read it {wide:?}");
}

/// **A surface's series in models holds it, its coefficients tight as the box shrinks**: each kind
/// as in `a_surfaces_series_holds_it`, its series read in Taylor models over a box, each coefficient's
/// model holding the point and first partials at points across it.
#[test]
fn a_surfaces_series_in_models_holds_it() {
    let meridian = Curve::BSpline(Arc::new(BSpline::rational(2,vec![0.,0.,0.,0.5,1.,1.,1.],vec![[2.,0.,0.],[3.,0.,1.],[2.5,0.,1.5],
        [2.,0.,2.]],vec![1.,0.7,0.9,1.]).unwrap()));
    let surfaces = [("a cone",Surface::Cone(tipped(),2.,0.3)),("a torus",Surface::Torus(tipped(),5.,1.5)),
        ("a sphere",Surface::Sphere(tipped(),3.)),("a surface of revolution across a knot",Surface::Revolution(tipped(),Arc::new(meridian)))];
    for (what,s) in &surfaces {
        for h in [0.05,0.005] {
            let (mu,mv) = (0.8,0.5);
            let x = jets::surface(s,Tay::var(0,Model::var(0,mu,h)),Tay::var(1,Model::var(1,mv,h))).unwrap_or_else(|| panic!("{what}: no series"));
            for i in 0..=4 { for j in 0..=4 {
                let d = [-1.+i as f64/2.,-1.+j as f64/2.];
                let (p,pu,pv) = s.d1([mu+h*d[0],mv+h*d[1]]);
                for k in 0..3 {
                    for (m,want,name) in [(x[k].c[0],p[k],"point"),(x[k].c[1],pu[k],"∂u"),(x[k].c[2],pv[k],"∂v")] {
                        let at = m.at([d[0],d[1],0.]);
                        let slack = 1e-12*(1.+want.abs());
                        assert!(at.lo()-slack <= want && want <= at.hi()+slack,"{what} at {h}, {d:?}: the {name}'s {k} {want} not in {at:?}");
                    }
                }
            } }
        }
    }
}
