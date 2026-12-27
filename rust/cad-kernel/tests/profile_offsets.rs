//! **Faces swept from a plane profile, offset** (#1030, contract/offsets.md): an ellipse swept
//! along a line and a spline turned about an axis, each moved along its normal onto the profile's
//! parallel swept or turned the same way — thickened, and their solids grown and shrunk, whole and
//! cut aslant, held to Steiner's and Pappus's integrals taken here from the profile alone; refused
//! where the face folds and where its meridian comes to the axis with no normal there.
use cad_kernel::build::{kept,prism,revolve,Profile,ProfileEdge};
use cad_kernel::geom::{Curve,Frame,V};
use cad_kernel::nurbs::BSpline;
use cad_kernel::offset::{grown,sheet_of,shelled,shrunk,thickened,Join,Side};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use cad_kernel::util::space::{add,dot,norm,scale,sub,unit};
use std::f64::consts::{PI,TAU};
use std::sync::Arc;

/// The plane the solids are cut along: through `(0, 0, H)`, climbing `tan TILT` along `x`.
const H: f64 = 6.;
const TILT: f64 = 0.3;

fn holds(what: &str,b: &Brep,want: f64) {
    b.check(1e-7).unwrap_or_else(|e| panic!("{what}: {e}"));
    let v = volume(b);
    assert!((v-want).abs() <= 1e-9*want,"{what}: {v} against {want} ({:e})",(v-want)/want);
}

/// Kept under the plane.
fn aslant(b: &Brep) -> Brep { kept(b,[0.,0.,H],[TILT.sin(),0.,-TILT.cos()],0.).unwrap() }

/// Gauss's rule over `[a, b]`, of 16 points on each of 8 pieces.
fn gauss(a: f64,b: f64,f: impl Fn(f64) -> f64) -> f64 {
    let rule = crate::common::rounds::gauss_legendre(16);
    let w = (b-a)/8.;
    (0..8).map(|k| rule.iter().map(|&(x,g)| g*f(a+w*(k as f64+0.5*(x+1.)))).sum::<f64>()).sum::<f64>()*0.5*w
}

/// The trapezoid rule over a turn, exact to rounding for a smooth periodic integrand.
fn turn(f: impl Fn(f64) -> f64) -> f64 { (0..N).map(|k| f(TAU*k as f64/N as f64)).sum::<f64>()*TAU/N as f64 }
const N: usize = 512;

/// The root of `f`, which rises through it, in `[a, b]`.
fn root(mut a: f64,mut b: f64,f: impl Fn(f64) -> f64) -> f64 {
    assert!(f(a) < 0. && f(b) > 0.,"no root within: {} and {}",f(a),f(b));
    for _ in 0..60 { let m = 0.5*(a+b); if f(m) < 0. { a = m } else { b = m } }
    0.5*(a+b)
}

/// **What a crease adds to its solid grown by `d`**: the sector of the ball's disc between the two
/// faces' normals `n(u)` and `m` at each point of the closed crease `c`, run along it — `∫ (α d²/2 −
/// d³/3 κN · ∫ e dφ) ds` over a turn, the crease's rates by differences of the eighth order.
fn crease(d: f64,c: impl Fn(f64) -> V,n: impl Fn(f64) -> V,m: V) -> f64 {
    turn(|u| {
        let h = TAU/N as f64;
        let at = |k: f64| c(u+k*h);
        let sum = |w: [f64;4],odd: f64| (1..=4).fold([0.;3],|s,k| add(s,scale(add(at(k as f64),scale(at(-(k as f64)),odd)),w[k-1])));
        let c1 = scale(sum([4./5.,-1./5.,4./105.,-1./280.],-1.),1./h);
        let c2 = scale(add(sum([8./5.,-1./5.,8./315.,-1./560.],1.),scale(at(0.),-205./72.)),1./(h*h));
        let s = norm(c1);
        let t = scale(c1,1./s);
        let k = scale(sub(c2,scale(t,dot(c2,t))),1./(s*s));
        let n = n(u);
        let (cos,b) = (dot(n,m),unit(sub(m,scale(n,dot(n,m)))));
        let a = cos.acos();
        let e = add(scale(n,a.sin()),scale(b,1.-cos));
        (0.5*a*d*d-d*d*d/3.*dot(k,e))*s
    })
}

/// The area within the closed curve `c` seen along `z`, by Green's theorem.
fn shadow(c: impl Fn(f64) -> V) -> f64 {
    turn(|u| {
        let h = TAU/N as f64;
        let d = |i: usize| [4./5.,-1./5.,4./105.,-1./280.].iter().enumerate()
            .map(|(k,w)| w*(c(u+(k+1) as f64*h)[i]-c(u-(k+1) as f64*h)[i])).sum::<f64>()/h;
        let p = c(u);
        0.5*(p[0]*d(1)-p[1]*d(0))
    })
}

// ---------------------------------------------------------------------------------------------
// An ellipse swept along a line

const AX: [f64;2] = [5.,3.];
const ELLIPSE_AREA: f64 = PI*AX[0]*AX[1];
fn ellipse_perimeter() -> f64 { turn(|u| (AX[0]*u.sin()).hypot(AX[1]*u.cos())) }

fn elliptic(tall: f64) -> Brep {
    extruded(ProfileEdge::Exact(Curve::Ellipse(Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]),AX[0],AX[1])),tall)
}
/// The same cylinder, its ellipse a closed rational spline.
fn rational(tall: f64) -> Brep { extruded(ProfileEdge::Spline(Arc::new(crate::brep::ellipse_spline(AX[0],AX[1]))),tall) }
fn extruded(e: ProfileEdge,tall: f64) -> Brep {
    prism(&Profile {names:vec![],origin:[0.;3],normal:[0.,0.,1.],loops:vec![vec![e]]},0.,tall).unwrap()
}

/// An elliptic cylinder's side cut aslant, thickened: the wall stands `H` tall on the mean, so it
/// is `H (P t ± π t²)`, and past the ellipse's least radius of curvature, `b²/a = 1.8`, refused.
pub(crate) fn ellipse_cut_aslant_thickened() -> Brep {
    thickened(&sheet_of(&aslant(&elliptic(10.)),&[0]).unwrap(),[0.,0.5],Join::Round).unwrap()
}

#[test]
fn an_ellipse_extruded_and_cut_aslant_is_thickened() {
    let p = ellipse_perimeter();
    holds("outward",&ellipse_cut_aslant_thickened(),H*(0.5*p+0.25*PI));
    let side = sheet_of(&aslant(&elliptic(10.)),&[0]).unwrap();
    holds("inward",&thickened(&side,[-0.5,0.],Join::Round).unwrap(),H*(0.5*p-0.25*PI));
    holds("both ways",&thickened(&side,[-1.7,2.],Join::Round).unwrap(),H*(3.7*p+PI*(4.-1.7*1.7)));
    thickened(&side,[-1.9,0.],Join::Round).expect_err("past its curvature it folds");
}

#[test]
fn an_ellipse_extruded_and_cut_aslant_is_shrunk() {
    // the parallel's region under the plane moved in, over the base moved up: its mean height
    let d = 0.5;
    let area = ELLIPSE_AREA-d*ellipse_perimeter()+PI*d*d;
    for b in [elliptic(10.),rational(10.)] {
        holds("shrunk",&shrunk(&aslant(&b),d,Join::Round).unwrap(),area*(H-d/TILT.cos()-d));
    }
}

#[test]
fn an_ellipse_extruded_and_cut_aslant_is_grown() {
    let d = 0.5;
    let rim = |z: f64| move |u: f64| { let x = AX[0]*u.cos(); [x,AX[1]*u.sin(),if z > 0. { z+x*TILT.tan() } else { 0. }] };
    let n = |u: f64| unit([u.cos()/AX[0],u.sin()/AX[1],0.]);
    let want = ELLIPSE_AREA*H+d*(ELLIPSE_AREA*(1.+1./TILT.cos()))+H*(d*ellipse_perimeter()+PI*d*d)
        +crease(d,rim(0.),n,[0.,0.,-1.])+crease(d,rim(H),n,[-TILT.sin(),0.,TILT.cos()]);
    for b in [elliptic(10.),rational(10.)] { holds("grown",&grown(&aslant(&b),d,Join::Round).unwrap(),want); }
}

// ---------------------------------------------------------------------------------------------
// A spline turned about an axis

/// A meridian in the half-plane of `x`, climbing from the axis's foot, the solid on its left: its
/// radius and height, moved `h` along its normal, and that normal.
struct Meridian(BSpline);

impl Meridian {
    fn bezier(p: Vec<[f64;2]>) -> Meridian {
        let d = p.len()-1;
        Meridian(BSpline::new(d,[vec![0.;d+1],vec![1.;d+1]].concat(),p.into_iter().map(|[x,z]| [x,0.,z]).collect()).unwrap())
    }
    /// Its point, its normal away from the solid, its speed and how fast its normal turns outward.
    fn at(&self,v: f64) -> ([f64;2],[f64;2],f64,f64) {
        let (c,d,dd) = self.0.d2(v);
        let s = d[0].hypot(d[2]);
        ([c[0],c[2]],[d[2]/s,-d[0]/s],s,(d[0]*dd[2]-d[2]*dd[0])/(s*s))
    }
    fn moved(&self,v: f64,h: f64) -> [f64;2] { let (p,n,..) = self.at(v); [p[0]+h*n[0],p[1]+h*n[1]] }
    /// How fast it goes, moved `h`: along the meridian `C'`, stretched as its normal turns.
    fn rate(&self,v: f64,h: f64) -> [f64;2] { let (_,n,s,k) = self.at(v); [-n[1]*(s+h*k),n[0]*(s+h*k)] }
    /// The normal's sweep over `[a, b]` at the turn `u` of one radian, up to `end`.
    fn swept(&self,[a,b]: [f64;2],end: f64) -> f64 {
        gauss(0.,end,|v| { let (p,n,s,k) = self.at(v); gauss(a,b,|h| (p[0]+h*n[0])*(s+h*k)) })
    }
    /// The solid it bounds with the plane at `z = 0` and the one at its top or its pole.
    fn turned(&self,by: f64) -> Brep {
        let [a,z] = [self.0.point(0.),self.0.point(1.)];
        let mut l = vec![ProfileEdge::Spline(Arc::new(self.0.clone()))];
        if z[0] > 1e-9 { l.push(ProfileEdge::Line {a:z,b:[0.,0.,z[2]]}); }
        l.push(ProfileEdge::Line {a:[0.,0.,z[2]],b:[0.;3]});
        l.push(ProfileEdge::Line {a:[0.;3],b:a});
        revolve(&Profile {names:vec![],origin:[0.;3],normal:[0.,-1.,0.],loops:vec![l]},[0.;3],[0.,0.,1.],by).unwrap()
    }
    /// Where, moved `h`, it meets the plane `z = c + x tan TILT` at the turn `u`.
    fn cut(&self,h: f64,c: f64,u: f64) -> f64 { root(0.,1.,|v| { let [r,z] = self.moved(v,h); z-c-r*u.cos()*TILT.tan() }) }
}

fn vase() -> Meridian { Meridian::bezier(vec![[4.,0.],[6.,3.],[3.,7.],[4.,10.]]) }
fn dome() -> Meridian { Meridian::bezier(vec![[4.,0.],[4.,6.],[0.,6.]]) }

fn side_of(b: &Brep) -> Brep {
    let side = (0..b.faces().len()).find(|&f| b.faces()[f].surface.kind() == "revolution").unwrap();
    sheet_of(b,&[side]).unwrap()
}

pub(crate) fn vase_side_cut_aslant_thickened() -> Brep {
    thickened(&side_of(&aslant(&vase().turned(TAU))),[0.,0.5],Join::Round).unwrap()
}
pub(crate) fn vase_side_thickened() -> Brep { thickened(&side_of(&vase().turned(TAU)),[-0.3,0.5],Join::Round).unwrap() }

#[test]
fn a_spline_turned_is_thickened() {
    for (what,m) in [("vase",vase()),("dome",dome())] {
        for s in [[0.,0.5],[-0.5,0.],[-0.3,0.5]] {
            for by in [TAU,2.] {
                holds(&format!("{what} by {by}, {s:?}"),&thickened(&side_of(&m.turned(by)),s,Join::Round).unwrap(),by*m.swept(s,1.));
            }
        }
    }
    thickened(&side_of(&dome().turned(TAU)),[-3.9,0.],Join::Round).expect_err("past its curvature it folds");
}

#[test]
fn a_spline_turned_and_cut_aslant_is_thickened() {
    let m = vase();
    let want = |s: [f64;2]| turn(|u| m.swept(s,m.cut(0.,H,u)));
    holds("outward",&vase_side_cut_aslant_thickened(),want([0.,0.5]));
    holds("inward",&thickened(&side_of(&aslant(&m.turned(TAU))),[-0.5,0.],Join::Round).unwrap(),want([-0.5,0.]));
}

#[test]
fn a_spline_turned_is_grown_and_shrunk() {
    let d = 0.5;
    for (what,m) in [("vase",vase()),("dome",dome())] {
        let b = m.turned(TAU);
        let ([a,z],[n0,n1]) = ([m.at(0.).0,m.at(1.).0],[m.at(0.).1,m.at(1.).1]);
        let rim = |p: [f64;2],n: [f64;2],out: f64| if p[0] > 1e-9 {
            PI*p[0]*p[0]*d+crease(d,move |u| [p[0]*u.cos(),p[0]*u.sin(),p[1]],move |u| [n[0]*u.cos(),n[0]*u.sin(),n[1]],[0.,0.,out])
        } else { 0. };
        let solid = PI*gauss(0.,1.,|v| m.moved(v,0.)[0].powi(2)*m.rate(v,0.)[1]);
        holds(&format!("{what} grown"),&grown(&b,d,Join::Round).unwrap(),solid+TAU*m.swept([0.,d],1.)+rim(a,n0,-1.)+rim(z,n1,1.));
        // shrunk: the meridian moved in, between the planes moved in
        let end = |h: f64| root(0.,1.,|v| m.moved(v,-d)[1]-h);
        let top = if z[0] > 1e-9 { end(z[1]-d) } else { 1. };
        holds(&format!("{what} shrunk"),&shrunk(&b,d,Join::Round).unwrap(),PI*gauss(end(d),top,|v| m.moved(v,-d)[0].powi(2)*m.rate(v,-d)[1]));
    }
}

#[test]
fn a_spline_turned_and_cut_aslant_is_shrunk() {
    let (m,d) = (vase(),0.5);
    // the flux of `(0, 0, z − d)`: out of the plane moved in, `c` over the base moved up at the
    // axis, and out of the side
    let c = H-d/TILT.cos();
    let low = root(0.,1.,|v| m.moved(v,-d)[1]-d);
    let want = turn(|u| {
        let end = m.cut(-d,c,u);
        let r = m.moved(end,-d)[0];
        (c-d)*r*r/2.+TILT.tan()*u.cos()*r*r*r/3.-gauss(low,end,|v| { let [r,z] = m.moved(v,-d); (z-d)*r*m.rate(v,-d)[0] })
    });
    holds("shrunk",&shrunk(&aslant(&m.turned(TAU)),d,Join::Round).unwrap(),want);
}

#[test]
fn a_spline_turned_and_cut_aslant_is_grown() {
    let (m,d) = (vase(),0.5);
    let b = aslant(&m.turned(TAU));
    let rim = |u: f64| { let r = m.moved(m.cut(0.,H,u),0.); [r[0]*u.cos(),r[0]*u.sin(),r[1]] };
    let n = |v: f64,u: f64| { let n = m.at(v).1; [n[0]*u.cos(),n[0]*u.sin(),n[1]] };
    let want = volume(&b)+turn(|u| m.swept([0.,d],m.cut(0.,H,u)))+PI*16.*d+shadow(rim)/TILT.cos()*d
        +crease(d,|u| [4.*u.cos(),4.*u.sin(),0.],|u| n(0.,u),[0.,0.,-1.])
        +crease(d,rim,|u| n(m.cut(0.,H,u),u),[-TILT.sin(),0.,TILT.cos()]);
    holds("grown",&grown(&b,d,Join::Round).unwrap(),want);
}

/// A closed spline turned: a ring on an ellipse of semi-axes 3 and 2, 8 off the axis, thickened,
/// grown and shrunk by Pappus's theorem.
#[test]
fn a_ring_on_a_closed_spline_is_grown_and_shrunk() {
    let e = crate::brep::ellipse_spline(3.,2.);
    let at = { let p = e.poles.iter().map(|p| [p[0]+8.,0.,p[1]]).collect(); e.with_poles(p) };
    let ring = revolve(&Profile {names:vec![],origin:[0.;3],normal:[0.,-1.,0.],loops:vec![vec![ProfileEdge::Spline(Arc::new(at))]]},
        [0.;3],[0.,0.,1.],TAU).unwrap();
    let p = turn(|u| (3.*u.sin()).hypot(2.*u.cos()));
    let (d,about) = (0.5,TAU*8.);
    holds("thickened",&thickened(&side_of(&ring),[0.,d],Join::Round).unwrap(),about*(p*d+PI*d*d));
    holds("grown",&grown(&ring,d,Join::Round).unwrap(),about*(6.*PI+p*d+PI*d*d));
    holds("shrunk",&shrunk(&ring,d,Join::Round).unwrap(),about*(6.*PI-p*d+PI*d*d));
}

/// A meridian that comes to the axis aslant has no normal there: its sweep is refused, naming why.
#[test]
fn a_turned_spline_with_no_normal_on_its_axis_is_refused() {
    let spire = Meridian::bezier(vec![[4.,0.],[2.,2.],[0.,8.]]).turned(TAU);
    let why = thickened(&side_of(&spire),[0.,0.5],Join::Round).unwrap_err().to_string();
    assert!(why.contains("no normal"),"{why}");
}

/// The vase hollowed to a wall, open at its top, where the wall's moved face runs out past the
/// opening, and at its foot, where it stops short and the rim's tube holds the rest: the solid
/// less its cavity, `π ∫ ρ² dz` up the meridian moved in, and round the rim's circle at the foot.
#[test]
fn a_turned_spline_is_hollowed_open_at_either_end() {
    let (m,t) = (vase(),0.3);
    let b = m.turned(TAU);
    let within = |h: f64| gauss(0.,1.,|v| m.moved(v,h)[0].powi(2)*m.rate(v,h)[1]);
    let cavity = |a: f64,z: f64| gauss(a,z,|v| m.moved(v,-t)[0].powi(2)*m.rate(v,-t)[1]);
    let at = |h: f64| root(0.,1.,|v| m.moved(v,-t)[1]-h);
    let open = |z: f64| (0..b.faces().len()).find(|&f| b.faces()[f].surface.kind() == "plane"
        && b.faces()[f].loops.iter().flatten().all(|c| (b[b[c.edge].v[0]].p[2]-z).abs() < 1.)).unwrap();
    let top = shelled(&b,&[open(10.)],t,Side::In,Join::Round).unwrap();
    holds("open at its top",&top,PI*(within(0.)-cavity(at(t),at(10.))));
    let foot = shelled(&b,&[open(0.)],t,Side::In,Join::Round).unwrap();
    let rim = gauss(0.,m.moved(0.,-t)[1],|z| (4.-(t*t-z*z).sqrt()).powi(2));
    holds("open at its foot",&foot,PI*(within(0.)-cavity(0.,at(10.-t))-rim));
}
