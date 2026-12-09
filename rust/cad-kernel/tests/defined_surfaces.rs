//! **A surface one feature makes is a definition the feature holds** (#1083): `Surface::Defined`,
//! read through `SurfaceDefinition` and never by its type, so `geom` names none of them and a new
//! one is added in its feature's module alone — here, in a test, outside the crate.
use cad_kernel::affine::Affine;
use cad_kernel::enclose::Patch;
use cad_kernel::geom::{Box3,DefinedSurface,Frame,Rigid,Surface,SurfaceDefinition,V};
use cad_kernel::util::interval::Iv;
use cad_kernel::util::space::{add,distance,scale};
use cad_kernel::KernelError;

/// `o + u x + v y + u v z` over `[-h, h]²`: a saddle the kernel has no kind for, defined by what a
/// definition must answer and nothing it may.
#[derive(Clone,Debug,PartialEq)]
struct Saddle { o: V,x: V,y: V,z: V,h: f64 }

impl Saddle {
    fn at(&self,[u,v]: [f64;2]) -> V { add(self.o,add(add(scale(self.x,u),scale(self.y,v)),scale(self.z,u*v))) }
}

impl SurfaceDefinition for Saddle {
    fn kind(&self) -> &'static str { "saddle" }
    fn d1(&self,[u,v]: [f64;2]) -> (V,V,V) { (self.at([u,v]),add(self.x,scale(self.z,v)),add(self.y,scale(self.z,u))) }
    fn enclose(&self,[u,v]: [[f64;2];2]) -> Patch<2> {
        let (u,v) = (Iv::new(u[0].min(u[1]),u[0].max(u[1])),Iv::new(v[0].min(v[1]),v[0].max(v[1])));
        let c = |w: V,k: usize| Iv::point(w[k]);
        let at = std::array::from_fn(|k| c(self.o,k)+u*c(self.x,k)+v*c(self.y,k)+u*v*c(self.z,k));
        let du = std::array::from_fn(|k| c(self.x,k)+v*c(self.z,k));
        let dv = std::array::from_fn(|k| c(self.y,k)+u*c(self.z,k));
        Patch {at,d:[du,dv],proved:true}
    }
    fn domain(&self) -> [[f64;2];2] { [[-self.h,self.h];2] }
    fn periods(&self) -> [Option<f64>;2] { [None;2] }
    fn breaks(&self,_: usize,_: [f64;2]) -> Vec<f64> { vec![] }
    fn bounds(&self,range: &mut dyn FnMut() -> [[f64;2];2]) -> Box3 {
        let b = self.enclose(range()).at.map(|x| x.bounds().unwrap());
        (b.map(|x| x[0]),b.map(|x| x[1]))
    }
    fn feature(&self) -> f64 { 1. }
    fn reach(&self) -> f64 { 2.*self.h }
    fn newton(&self,p: V,hint: [f64;2]) -> [f64;2] { let _ = hint; self.inverse(p) }
    fn inverse(&self,p: V) -> [f64;2] {
        let n = 128;
        let at = |i: usize,j: usize| [-self.h+2.*self.h*i as f64/n as f64,-self.h+2.*self.h*j as f64/n as f64];
        (0..=n).flat_map(|i| (0..=n).map(move |j| (i,j))).map(|(i,j)| at(i,j))
            .min_by(|a,b| distance(self.at(*a),p).total_cmp(&distance(self.at(*b),p))).unwrap()
    }
    fn moved(&self,m: &Rigid) -> DefinedSurface {
        DefinedSurface::new(Saddle {o:m.point(self.o),x:m.vector(self.x),y:m.vector(self.y),z:m.vector(self.z),h:self.h})
    }
    fn reflected(&self,_: &Frame,_: &Rigid) -> Result<(Surface,bool),KernelError> {
        Err(KernelError::failed("a saddle is not reflected"))
    }
}

fn saddle(h: f64) -> Surface {
    Surface::Defined(Frame::WORLD,DefinedSurface::new(Saddle {o:[1.,2.,3.],x:[1.,0.,0.],y:[0.,1.,0.],z:[0.,0.,0.5],h}))
}

/// **A surface defined outside the crate is read as every surface is**: its kind, its point and
/// partials, its domain, its box holding every point, its foot; moved by what it answers; and what
/// it may answer and does not is refused or wrapped — no parallel stood off it, its
/// affine image wrapped, its reflection refused by its own words.
#[test]
fn a_surface_defined_outside_the_crate_is_read_as_every_surface_is() {
    let s = saddle(1.);
    assert_eq!(s.kind(),"saddle");
    assert_eq!(s.periods(),[None,None]);
    assert_eq!(cad_kernel::query::domain(&s),Some([[-1.,1.],[-1.,1.]]));
    assert!(!s.has_parallel(),"what it does not answer is refused");
    let (lo,hi) = s.bounds_over(|| [[-0.5,1.],[-1.,0.25]]);
    for i in 0..=20 {
        for j in 0..=20 {
            let (u,v) = (-0.5+1.5*i as f64/20.,-1.+1.25*j as f64/20.);
            let p = s.point([u,v]);
            assert!((0..3).all(|k| p[k] >= lo[k] && p[k] <= hi[k]),"{p:?} outside its box");
            assert!(distance(p,[1.+u,2.+v,3.+0.5*u*v]) <= 1e-15,"its point at {u}, {v}");
            let found = s.inverse(p);
            assert!(distance(s.point(found),p) <= 0.03,"its foot at {u}, {v}: {found:?}");
        }
    }
    // moved, it is still a saddle; under a shear, wrapped; reflected, refused by its own words
    let m = Rigid::turn([0.;3],[0.,0.,1.],0.5);
    let moved = s.moved(&m);
    assert_eq!(moved.kind(),"saddle");
    assert!(distance(moved.point([0.3,-0.7]),m.point(s.point([0.3,-0.7]))) <= 1e-14);
    let shear = Affine::new([[1.,0.7,0.],[0.,1.,0.],[0.,0.,2.]],[0.,1.,0.]).unwrap();
    let (sheared,_) = s.mapped(&shear);
    assert_eq!(sheared.kind(),"affine");
    assert!(distance(sheared.point([0.3,-0.7]),shear.point(s.point([0.3,-0.7]))) <= 1e-14);
    let mirror = Rigid {r:[[1.,0.,0.],[0.,1.,0.],[0.,0.,-1.]],t:[0.;3]};
    let refused = s.reflected(&mirror).unwrap_err();
    assert!(refused.to_string().contains("a saddle is not reflected"),"{refused}");
}

/// **Two defined surfaces are one where their definitions are**: of one type and equal by its own
/// `PartialEq`; read back as their type by `Surface::defined` alone.
#[test]
fn two_defined_surfaces_are_one_where_their_definitions_are() {
    let (one,again,other) = (saddle(1.),saddle(1.),saddle(2.));
    assert_eq!(one,again,"two holdings of one definition");
    assert_ne!(one,other,"a definition over another square");
    assert_ne!(one,Surface::Plane(Frame::WORLD),"a surface of the core");
    assert_eq!(one.defined::<Saddle>().map(|s| s.h),Some(1.));
    assert!(Surface::Plane(Frame::WORLD).defined::<Saddle>().is_none());
}

/// **The pair forms are rows of (kind, kind, form), each turned off by its name** (#1083): a plane
/// and a cylinder it slants across are met in closed form, and traced with that row bypassed; a
/// surface no row names the kind of — a saddle defined outside the crate — is traced beside a plane.
#[test]
fn a_pair_form_is_a_row_read_by_kind_and_bypassed_by_its_name() {
    use cad_kernel::ssi::{bypassing,intersect,Recognised,Ssi};
    let plane = Surface::Plane(Frame::new([0.;3],[0.,0.6,0.8],[1.,0.,0.]));
    let cylinder = Surface::Cylinder(Frame::WORLD,2.);
    for (a,b) in [(&plane,&cylinder),(&cylinder,&plane)] {
        let Ssi::Curves(met) = intersect(a,b,1e-9) else { panic!("a plane and a cylinder in closed form") };
        assert_eq!(met.iter().map(|c| c.kind()).collect::<Vec<_>>(),["ellipse"]);
        assert_eq!(bypassing(&[Recognised::PlaneCylinder],|| intersect(a,b,1e-9)),Ssi::Traced);
    }
    assert_eq!(intersect(&plane,&saddle(1.),1e-9),Ssi::Traced);
    assert_eq!(intersect(&saddle(1.),&plane,1e-9),Ssi::Traced);
}
