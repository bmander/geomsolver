//! **What a common that holds nothing says** (contract/booleans.md): two solids whose common is empty
//! share nothing deeper than `boolean::SHARED` tolerances, however they touch and however they stand.
use cad_kernel::boolean::{combined,Op,SHARED};
use cad_kernel::build::{block,cone,disc,prism,revolve,sphere,torus};
use cad_kernel::geom::{tolerance,Rigid,V};
use cad_kernel::topo::Brep;
use cad_kernel::util::rng::Rng;
use cad_kernel::util::space::{cross,dot,unit};

const Z: V = [0.,0.,1.];

fn turned(axis: V,angle: f64,t: V) -> Rigid {
    let (k,s,c) = (unit(axis),angle.sin(),angle.cos());
    Rigid {r:std::array::from_fn(|i| std::array::from_fn(|j| {
        let e: V = std::array::from_fn(|n| f64::from(u8::from(n == j)));
        e[i]*c+cross(k,e)[i]*s+k[i]*dot(k,e)*(1.-c)
    })),t}
}
fn moved(b: &Brep,t: V) -> Brep { b.moved(&Rigid {t,..Rigid::identity()}) }
fn drum(r: f64,z0: f64,z1: f64) -> Brep { prism(&disc([0.;3],Z,r),z0,z1).unwrap() }
fn lying(r: f64,half: f64,at: V) -> Brep { prism(&disc(at,[0.,1.,0.],r),-half,half).unwrap() }
fn cut(a: &Brep,b: &Brep) -> Brep { combined(a,b,Op::Cut,0.).unwrap() }
fn plate() -> Brep { block([-10.,-10.,-5.],[10.,10.,0.]).unwrap() }

/// Two solids in every kind of contact, the second sunk `d` into the first.
fn pairs() -> Vec<(&'static str,Box<dyn Fn(f64) -> (Brep,Brep)>)> {
    let cube = || block([-4.;3],[4.;3]).unwrap();
    vec![
        ("flat on flat",Box::new(|d| (plate(),block([-8.,-7.,-d],[8.,7.,6.]).unwrap()))),
        ("shaft in bore",Box::new(|d| (cut(&drum(20.,0.,10.),&drum(8.,-5.,15.)),drum(8.+d,-10.,20.)))),
        ("cone in seat",Box::new(|d| (cut(&drum(12.,0.,6.),&cone([0.,0.,-1.],Z,1.,11.,10.).unwrap()),
            cone([0.,0.,-d*2f64.sqrt()],Z,2.,7.5,5.5).unwrap()))),
        ("ball in seat",Box::new(|d| (cut(&drum(10.,-10.,0.),&sphere([0.;3],Z,5.).unwrap()),sphere([0.;3],[0.,1.,0.],5.+d).unwrap()))),
        ("drum along plane",Box::new(|d| (plate(),lying(5.,6.,[0.,0.,5.-d])))),
        ("drum along drum",Box::new(|d| (drum(8.,0.,10.),moved(&drum(5.,2.,12.),[13.-d,0.,0.])))),
        ("edge along plane",Box::new(move |d| (plate(),cube().moved(&turned([0.,1.,0.],0.6,[0.,0.,4.*(0.6f64.sin()+0.6f64.cos())-d]))))),
        ("ball on plane",Box::new(|d| (plate(),sphere([1.,2.,5.-d],Z,5.).unwrap()))),
        ("ball on drum",Box::new(|d| (drum(8.,-10.,10.),sphere([11.-d,0.,1.],Z,3.).unwrap()))),
        ("crossed drums",Box::new(|d| (lying(8.,10.,[0.;3]),prism(&disc([0.,0.,16.-d],[1.,0.,0.],8.),-10.,10.).unwrap()))),
        ("corner on plane",Box::new(|d| { let n = unit([1.,1.,1.]); let m = turned(cross(n,Z),dot(n,Z).acos(),[0.;3]);
            (plate(),moved(&block([-4.;3],[4.;3]).unwrap().moved(&m),[0.,0.,4.*3f64.sqrt()-d])) })),
        ("edge across edge",Box::new(move |d| { let h = 4.*2f64.sqrt(); let q = std::f64::consts::FRAC_PI_4;
            (cube().moved(&turned([0.,1.,0.],q,[0.;3])),cube().moved(&turned([1.,0.,0.],q,[0.,0.,2.*h-d]))) })),
        ("apex on plane",Box::new(|d| (plate(),cone([0.,0.,-d],Z,0.,4.,6.).unwrap()))),
        ("ring on plane",Box::new(|d| (plate(),torus([0.,0.,2.-d],Z,6.,2.).unwrap()))),
        ("ball in bore",Box::new(|d| (cut(&drum(20.,0.,10.),&drum(8.,-5.,15.)),sphere([0.,0.,5.],Z,8.+d).unwrap()))),
        ("leaning on plane",Box::new(|d| (plate(),block([0.,-4.,0.],[8.,4.,5.]).unwrap().moved(&turned([0.,1.,0.],d/8.,[0.;3]))))),
        ("leaning shaft",Box::new(|d| (cut(&drum(20.,0.,10.),&drum(8.,-5.,15.)),drum(8.,0.,10.).moved(&turned([0.,1.,0.],d/10.,[0.;3]))))),
        ("dome on dome",Box::new(|d| (sphere([0.;3],Z,5.).unwrap(),sphere([2.,1.,2.].map(|x| x*(9.-d)/3.),[1.,0.,0.],4.).unwrap()))),
        ("turned on plane",Box::new(|d| (plate(),moved(&revolve(&disc([3.,0.,2.],[0.,1.,0.],2.),[0.;3],Z,1.).unwrap(),[0.,0.,-d])))),
    ]
}

/// `pair` with the second sunk `k` tolerances into the first, and both moved by `m`.
fn sunk(pair: &dyn Fn(f64) -> (Brep,Brep),k: f64,m: &Rigid) -> (Brep,Brep) {
    let (a,b) = pair(0.);
    let size = a.moved(m).size().max(b.moved(m).size());
    let (a,b) = pair(k*tolerance(size));
    (a.moved(m),b.moved(m))
}

fn poses(n: usize) -> Vec<Rigid> {
    let mut rng = Rng::new(1936);
    std::iter::once(Rigid::identity()).chain((1..n).map(|_| {
        let mut way = || -> V { unit(std::array::from_fn(|_| rng.uniform(-1.,1.))) };
        let (axis,t) = (way(),way());
        turned(axis,rng.uniform(0.,3.),t.map(|x| 30.*x))
    })).collect()
}

/// **An overlap past what is stated is never read as nothing**, in any kind of contact and however the
/// two stand: a film of it, or a refusal by name.
#[test]
fn two_solids_whose_common_is_empty_share_nothing_deeper_than_is_stated() {
    for (name,pair) in pairs() {
        for (i,m) in poses(6).iter().enumerate() {
            for k in [1.,1.5,4.,64.].map(|k| k*SHARED) {
                let (a,b) = sunk(&*pair,k,m);
                let empty = combined(&a,&b,Op::Common,0.).is_ok_and(|c| c.faces().is_empty());
                assert!(!empty,"{name}, pose {i}: {k} tolerances deep and nothing in common");
            }
        }
    }
}

/// **Two that touch share nothing**, and two a few tolerances clear of each other: no sliver is made of
/// the rounding of placing them.
#[test]
fn two_solids_that_touch_have_nothing_in_common() {
    let mut wrong = vec![];
    for (name,pair) in pairs() {
        for (i,m) in poses(6).iter().enumerate() {
            // (a shaft leaning either way in its bore is into it)
            let apart: &[f64] = if name == "leaning shaft" { &[0.] } else { &[0.,-1.,-4.,-SHARED] };
            for &k in apart {
                let (a,b) = sunk(&*pair,k,m);
                match combined(&a,&b,Op::Common,0.) {
                    Ok(c) if c.faces().is_empty() => {}
                    Ok(c) => wrong.push(format!("{name}, pose {i}, {k}: {} faces",c.faces().len())),
                    Err(e) => wrong.push(format!("{name}, pose {i}, {k}: {e}")),
                }
            }
        }
    }
    assert!(wrong.is_empty(),"{wrong:#?}");
}
