//! **A swept section reflected**: a face family's wall over a line, a round or a spline is linear in
//! its edge's points and directions, so its image is the wall of those reflected, at its own
//! `(u, s)`; a blend's is its edges reflected and carried by the carry's image.  A B-rep of either
//! is reflected as any other is.
use cad_kernel::boolean::{combined,Op};
use cad_kernel::family::{Rail,Rim,Run,Sheet,Stations,Wall,NODES};
use cad_kernel::blend::{Blend,Iso,SheetCut};
use cad_kernel::geom::{Carry,Curve,DefinedSurface,Frame,Rigid,Surface};
use cad_kernel::props::volume;
use cad_kernel::topo::Brep;
use cad_kernel::util::space::{add,cross,distance,dot,scale};
use std::f64::consts::PI;
use std::sync::Arc;

type V = [f64;3];

/// A wall whose edge has the numbers `n(s)` at the station `s` of `[0, 1]`.
fn wall(run: Run,n: impl Fn(f64) -> Vec<f64>) -> Arc<Sheet> {
    let at = vec![NODES.map(|t| (t+1.)/2.)];
    let nodes = at[0].iter().map(|&s| n(s)).collect();
    Arc::new(Sheet::new(run,Arc::new(Stations::new(vec![[0.,1.]],at).unwrap()),nodes,false).unwrap())
}

/// A half disc's straight side and its arc, of radius `2 + s` at the height `3 s`.
fn half_disc() -> [Arc<Sheet>;2] {
    [wall(Run::Line,|s| vec![-2.-s,0.,3.*s, 2.+s,0.,3.*s]),
     wall(Run::Round,|s| vec![0.,0.,3.*s, 2.+s,0.,0., 0.,2.+s,0., PI])]
}

/// The half cone they and two planes bound: `∫ ½π(2 + s)² 3 ds = 9.5 π`.
fn half_cone() -> Brep {
    let walls = half_disc().into_iter().zip(["flat","round"]).map(|(sheet,name)| Wall {sheet,name:name.into()}).collect();
    cad_kernel::family(&[walls],0.,None).unwrap()
}

/// A cubic edge that rises and leans as it goes.
fn bowed() -> Arc<Sheet> {
    let run = Run::Spline {degree:3,knots:vec![0.,0.,0.,0.,1.,1.,1.,1.],weights:Some(vec![1.,0.8,1.2,1.])};
    wall(run,|s| vec![0.,s*s,3.*s, 1.,2.-s,3.*s, 3.,2.+s,3.*s, 4.,0.,3.*s, 0.,1.])
}

/// Reflected in a plane square to no axis, off the origin.
fn mirror() -> Rigid {
    let n: V = [2./7.,3./7.,6./7.];
    let r = std::array::from_fn(|i| std::array::from_fn(|j| f64::from(u8::from(i == j))-2.*n[i]*n[j]));
    Rigid {r,t:scale(n,1.5)}
}

/// Its walls, their rails and their rims: each point the reflection of the preimage's at the same
/// parameters, and `S_u × S_v` turned.
#[test]
fn a_familys_walls_are_reflected_point_for_point() {
    let m = mirror();
    assert!(m.reflects());
    let [flat,round] = half_disc();
    for sheet in [flat,round,bowed()] {
        let f = Frame {o:[0.;3],x:[1.,0.,0.],y:[0.,1.,0.],z:[0.,0.,1.]};
        let s = Surface::Defined(f,DefinedSurface::new((*sheet).clone()));
        let (image,flip) = s.reflected(&m).unwrap();
        assert!(!flip);
        let curve = |c: Curve| { let i = c.reflected(&m).unwrap(); (c,i) };
        for i in 0..=8 {
            let u = f64::from(i)/8.;
            let (rail,rail_image) = curve(Rail::curve(sheet.clone(),u));
            let (rim,rim_image) = curve(Rim::curve(sheet.clone(),u));
            for j in 0..=8 {
                let v = f64::from(j)/8.;
                let ((p,pu,pv),(q,qu,qv)) = (s.d1([u,v]),image.d1([u,v]));
                assert!(distance(q,m.point(p)) <= 1e-13*10.,"{u} {v}");
                let n = cross(pu,pv);
                let sum = add(cross(qu,qv),m.vector(n));
                assert!(dot(sum,sum).sqrt() <= 1e-12*(1.+dot(n,n).sqrt()),"{u} {v}: {sum:?}");
                assert!(distance(rail_image.point(v),m.point(rail.point(v))) <= 1e-13*10.);
                assert!(distance(rim_image.point(v),m.point(rim.point(v))) <= 1e-13*10.);
            }
        }
    }
}

/// A swept section's faces, a thread's and a drafted one's: their patches, their rails and a plane's
/// cut of the screwed sheet, point for point as the family's walls are.
#[test]
fn a_screwed_sections_faces_are_reflected_point_for_point() {
    let m = mirror();
    let screw = Carry::Screw {center:[1.,2.,0.],axis:[0.,0.,1.],angle:2.5,advance:3.};
    let line = |a: V,b: V| Curve::Line {p:a,d:std::array::from_fn(|k| b[k]-a[k])};
    let f = Frame {o:[6.,2.,0.],x:[1.,0.,0.],y:[0.,0.,1.],z:[0.,-1.,0.]};
    let ruled = line([5.,2.,0.],[8.,2.,1.]);
    let sheet = Blend::of(ruled.clone(),[0.,1.],ruled,[0.,1.],screw,false);
    let taper = Blend::of(Curve::Circle(f,2.),[0.,2.],Curve::Circle(f,1.5),[0.1,1.9],screw,false);
    let drafted = Blend::of(line([0.;3],[4.,0.,0.]),[0.,1.],line([1.,1.,0.],[3.,1.,0.]),[0.,1.],Carry::Line {delta:[0.,0.,5.]},false);
    let cut = SheetCut::new(Arc::new(sheet.clone()),[0.,0.,1.],1.2,Vec::new()).unwrap().curve();
    let image = cut.reflected(&m).unwrap();
    for i in 0..=8 {
        let t = f64::from(i)/8.;
        assert!(distance(image.point(t),m.point(cut.point(t))) <= 1e-11,"{t}");
    }
    for blend in [sheet,taper,drafted] {
        let blend = Arc::new(blend);
        let s = Surface::Defined(f,DefinedSurface::new((*blend).clone()));
        let (image,flip) = s.reflected(&m).unwrap();
        assert!(!flip);
        for i in 0..=8 {
            let u = f64::from(i)/8.;
            let rail = Iso::curve(blend.clone(),u);
            let rail_image = rail.reflected(&m).unwrap();
            for j in 0..=8 {
                let v = f64::from(j)/8.;
                let ((p,pu,pv),(q,qu,qv)) = (s.d1([u,v]),image.d1([u,v]));
                assert!(distance(q,m.point(p)) <= 1e-12,"{u} {v}");
                assert!(distance(qu,m.vector(pu)) <= 1e-11 && distance(qv,m.vector(pv)) <= 1e-11,"{u} {v}");
                assert!(distance(rail_image.point(v),m.point(rail.point(v))) <= 1e-12);
            }
        }
    }
}

/// The half cone reflected holds and measures `9.5 π`; reflected in its flat side and united with
/// itself it is the whole cone, `19 π`.
#[test]
fn a_reflected_family_is_a_solid_of_the_same_volume() {
    let half = half_cone();
    assert!((volume(&half)-9.5*PI).abs() <= 1e-9*30.,"{}",volume(&half));
    let image = half.reflected(&mirror()).unwrap();
    image.check(1e-7).unwrap();
    assert!((volume(&image)-9.5*PI).abs() <= 1e-9*30.,"{}",volume(&image));
    let across = Rigid {r:[[1.,0.,0.],[0.,-1.,0.],[0.,0.,1.]],t:[0.;3]};
    let whole = combined(&half,&half.reflected(&across).unwrap(),Op::Union,1e-9).unwrap();
    whole.check(1e-7).unwrap();
    assert!((volume(&whole)-19.*PI).abs() <= 1e-9*60.,"{}",volume(&whole));
}
