//! **A curve one feature makes is a definition the feature holds** (#1083): `Curve::Defined`, read
//! through `CurveDefinition` and never by its type, so `geom` names none of them and a new one is
//! added in its feature's module alone — here, in a test, outside the crate.
use cad_kernel::affine::Affine;
use cad_kernel::enclose::Patch;
use cad_kernel::geom::{Box3,Curve,CurveDefinition,Defined,Frame,Rigid,V};
use cad_kernel::trochoid::{Term,Trochoid};
use cad_kernel::util::interval::Iv;
use cad_kernel::util::space::{add,distance,norm,scale};
use cad_kernel::KernelError;

/// `o + t x + t² y` over `span`: a curve the kernel has no kind for, defined by what a definition
/// must answer and nothing it may.
#[derive(Clone,Debug,PartialEq)]
struct Parabola { o: V,x: V,y: V,span: [f64;2] }

impl CurveDefinition for Parabola {
    fn kind(&self) -> &'static str { "parabola" }
    fn whose(&self) -> &'static str { "a parabola's" }
    fn d2(&self,t: f64) -> (V,V,V) { (add(self.o,add(scale(self.x,t),scale(self.y,t*t))),add(self.x,scale(self.y,2.*t)),scale(self.y,2.)) }
    fn enclose(&self,[t0,t1]: [f64;2]) -> Patch<1> {
        let t = Iv::new(t0,t1);
        let at = std::array::from_fn(|k| Iv::point(self.o[k])+t*Iv::point(self.x[k])+t*t*Iv::point(self.y[k]));
        let d = std::array::from_fn(|k| Iv::point(self.x[k])+Iv::point(2.)*t*Iv::point(self.y[k]));
        Patch {at,d:[d],proved:true}
    }
    fn domain(&self) -> Option<[f64;2]> { Some(self.span) }
    fn period(&self) -> Option<f64> { None }
    fn breaks(&self,_: [f64;2]) -> Vec<f64> { vec![] }
    fn bounds(&self,[t0,t1]: [f64;2]) -> Box3 {
        let e = self.enclose([t0,t1]);
        let b = e.at.map(|x| x.bounds().unwrap());
        (b.map(|x| x[0]),b.map(|x| x[1]))
    }
    fn speed(&self) -> f64 { self.span.iter().map(|&t| norm(self.d2(t).1)).fold(0.,f64::max) }
    fn inverse(&self,p: V) -> f64 {
        let [a,b] = self.span;
        (0..=256).map(|k| a+(b-a)*k as f64/256.).min_by(|s,t| distance(self.point(*s),p).total_cmp(&distance(self.point(*t),p))).unwrap()
    }
    fn moved(&self,m: &Rigid) -> Curve {
        Curve::Defined(Defined::new(Parabola {o:m.point(self.o),x:m.vector(self.x),y:m.vector(self.y),span:self.span}))
    }
    fn reflected(&self,m: &Rigid) -> Result<Curve,KernelError> { Ok(self.moved(m)) }
    /// An affine map carries a parabola to a parabola: its point and its two vectors mapped.
    fn mapped(&self,a: &Affine) -> Option<(Curve,[f64;2])> {
        Some((Curve::Defined(Defined::new(Parabola {o:a.point(self.o),x:a.vector(self.x),y:a.vector(self.y),span:self.span})),[1.,0.]))
    }
}

fn parabola() -> Curve { Curve::Defined(Defined::new(Parabola {o:[1.,2.,3.],x:[1.,0.,0.],y:[0.,0.5,0.],span:[-2.,3.]})) }

/// **A curve defined outside the crate is read as every curve is**: its kind, its point and its
/// derivatives, its span as its domain, its box holding every point, its foot, its enclosure; moved
/// and mapped by what it answers; and what it may answer and does not is refused — no foot refined
/// from a hint, no plane it lies in.
#[test]
fn a_curve_defined_outside_the_crate_is_read_as_every_curve_is() {
    let c = parabola();
    assert_eq!(c.kind(),"parabola");
    assert_eq!(c.period(),None);
    assert_eq!(cad_kernel::geom::curve_domain(&c),Some([-2.,3.]));
    assert_eq!(c.exact_span(),None,"no span it is read exactly over: it does not say one");
    let (lo,hi) = c.bounds([-1.,2.5]);
    for k in 0..=50 {
        let t = -1.+3.5*k as f64/50.;
        let p = c.point(t);
        assert!((0..3).all(|j| p[j] >= lo[j] && p[j] <= hi[j]),"{p:?} outside its box");
        assert!(distance(p,[1.+t,2.+0.5*t*t,3.]) <= 1e-15,"its point at {t}");
        assert!(distance(c.tangent(t),[1.,t,0.]) <= 1e-15,"its rate at {t}");
        let found = c.inverse(p);
        assert!((found-t).abs() <= 0.02,"its foot at {t}: {found}");
    }
    let Curve::Defined(d) = &c else { unreachable!() };
    assert!(d.refined([0.;3],0.).is_none() && d.flat().is_none(),"what it does not answer is refused");
    // moved, it is still a parabola; under a shear, its own image, not wrapped
    let m = Rigid::turn([0.;3],[0.,0.,1.],0.5);
    let moved = c.moved(&m);
    assert_eq!(moved.kind(),"parabola");
    assert!(distance(moved.point(1.5),m.point(c.point(1.5))) <= 1e-14);
    let shear = Affine::new([[1.,0.7,0.],[0.,1.,0.],[0.,0.,2.]],[0.,1.,0.]).unwrap();
    let (image,[al,be]) = c.mapped(&shear);
    assert_eq!((image.kind(),al,be),("parabola",1.,0.));
    assert!(distance(image.point(0.7),shear.point(c.point(0.7))) <= 1e-14);
}

/// **Two defined curves are one exactly where their definitions are equal**: a definition's own
/// `PartialEq` decides, across two holdings of it; a definition of another type, or a curve of the
/// closed core, is never the same; and it shows itself as the definition does.
#[test]
fn two_defined_curves_are_one_where_their_definitions_are() {
    let frame = Frame::new([0.;3],[0.,0.,1.],[1.,0.,0.]);
    let terms = vec![Term {a:[3.,0.],b:[0.,0.],w:1.},Term {a:[0.5,0.],b:[0.,0.],w:3.}];
    let one = Trochoid::of(frame,terms.clone(),[0.,6.],[0.;2]).curve();
    let again = Trochoid::of(frame,terms.clone(),[0.,6.],[0.;2]).curve();
    let other = Trochoid::of(frame,terms,[0.,5.],[0.;2]).curve();
    assert_eq!(one,again,"two holdings of one definition");
    assert_ne!(one,other,"a definition over another span");
    assert_ne!(one,parabola(),"definitions of two types");
    assert_ne!(one,Curve::Circle(frame,3.),"a curve of the core");
    assert!(format!("{one:?}").starts_with("Defined(Trochoid {"),"{one:?}");
    // the feature that made it reads it back as its own; no other type reads it
    let Curve::Defined(d) = &one else { unreachable!() };
    assert_eq!(d.of::<Trochoid>().map(|t| t.span),Some([0.,6.]));
    assert!(d.of::<Parabola>().is_none());
    assert_eq!((one.kind(),d.whose()),("trochoid","a point's path's"));
}
